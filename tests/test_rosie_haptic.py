"""Rosie driven from a haptic arm (kits/rosie/rosie_haptic_control.py): the handle's axes drive the base, its pose the arm."""

import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml
from hebi.experimental import ButtonState, HapticHandleState
from test_rosie import base, wheel_velocity  # noqa: F401 - fixtures

from kits.common.input_device import InputDevice, run
from kits.haptic.force_feedback import HapticForceFeedback, PositionErrorForce
from kits.haptic.haptic_input import HapticBindings
from kits.haptic.haptic_teleop import HapticPoseDevice
from kits.rosie.rosie_base import RosieBaseController
from kits.rosie.rosie_haptic_control import CONFIG_DIR, OmniBaseAxes, RosieHapticDevice, main

UP, PRESS = ButtonState.UP, ButtonState.PRESS


def handle(floating=True, b1=UP, b4=UP, **axes):
    """Handle state with the axes in volts; untouched axes rest at 2.5 V."""
    a = {f"a{i}": axes.get(f"a{i}", 2.5) for i in range(1, 6)}
    return HapticHandleState(floating, b1, UP, UP, b4, **a)


def xyr(v):
    return (v.x, v.y, v.rz)


def test_base_axes_drive_the_chassis_like_the_phone_and_unset_axes_stay_still():
    axes = OmniBaseAxes.from_config({"forward": "a2", "ccw": "-a3"})
    velocity = axes.velocity(handle(a1=5.0, a2=2.5 + 0.55 * 2.5, a3=0.0))
    assert xyr(velocity) == pytest.approx((0.125, 0.0, 2.0)), "cubed, turn up to 2 rad/s"
    assert xyr(OmniBaseAxes.from_config(None).velocity(handle(a1=5.0, a2=5.0))) == (0.0, 0.0, 0.0)
    assert OmniBaseAxes.from_config({"center": 1.65, "forward": "a2"}).forward.center == 1.65, "calibration applies to every axis"
    for bad in ({"turn": "a3"}, {"span": 0.0, "forward": "a1"}, {"deadzone": 1.0, "forward": "a1"}):
        with pytest.raises(ValueError):
            OmniBaseAxes.from_config(bad)


def test_rosies_haptic_config_has_valid_buttons_and_axes():
    cfg = yaml.safe_load((Path(CONFIG_DIR) / "haptic.cfg.yaml").read_text())
    HapticBindings.from_config(cfg["buttons"])
    axes = OmniBaseAxes.from_config(cfg["base_axes"])
    assert axes.forward and axes.left and axes.ccw
    assert cfg["family"] and cfg["name"], "HapticArm.from_config needs both"


def haptic_device(haptic, *, buttons=None):
    pose_device = HapticPoseDevice(
        haptic,
        HapticBindings.from_config(buttons or {"teleop": "b1:hold"}),
        HapticForceFeedback(haptic, PositionErrorForce()),
        period=0.0,
    )
    return RosieHapticDevice(pose_device, OmniBaseAxes.from_config({"forward": "a2", "left": "-a1"}))


def fake_arm_control(handlers=None):
    """Enough of a controller for the force feedback and the teleop toggle reset to attach to."""
    handlers = [] if handlers is None else handlers
    return SimpleNamespace(add_transition_handler=handlers.append, add_update_handler=handlers.append)


def test_each_sample_gives_the_base_its_axes_and_the_arm_its_pose(haptic):
    device = haptic_device(haptic)
    assert isinstance(device, InputDevice)
    device.attach([object(), fake_arm_control()])
    assert device.poll() is None, "no feedback yet"

    haptic.sample(handle(b1=PRESS, a2=5.0, a1=5.0), xyz=[0.1, 0.0, 0.0])
    base_inputs, arm_inputs = device.poll()
    assert xyr(base_inputs) == (1.0, -1.0, 0.0)
    assert arm_inputs.active and np.allclose(arm_inputs.xyz, [0.1, 0.0, 0.0]), "the handle's position only drives the arm"
    assert device.poll() is None, "nothing new: the controllers' input timeouts count it"

    haptic.sample(handle(floating=False, a2=0.0))
    base_inputs, arm_inputs = device.poll()
    assert base_inputs.x == -1.0 and not arm_inputs.active, "the base drives with the handle docked; the arm doesn't track"


def test_the_controllers_given_decide_whether_the_arm_gets_inputs_and_force_feedback(haptic):
    handlers = []
    haptic_device(haptic).attach([object(), fake_arm_control(handlers)])
    assert len(handlers) == 3, "force feedback, and the teleop toggle reset"

    device = haptic_device(haptic)
    with pytest.raises(RuntimeError, match="attach"):
        device.poll()
    device.attach([object()])
    haptic.sample(handle(a2=5.0))
    (base_inputs,) = device.poll()
    assert base_inputs.x == 1.0, "without an arm, one input: the base's"
    for controllers in ([], [object()] * 3):
        with pytest.raises(ValueError):
            haptic_device(haptic).attach(controllers)


def test_the_haptic_drives_the_imitated_base_until_quit(base, haptic, tmp_path):  # noqa: F811 - fixture
    haptic.running = False
    haptic.start = lambda: setattr(haptic, "running", True)
    haptic.stop = lambda: setattr(haptic, "running", False)
    device = haptic_device(haptic, buttons={"quit": "b4:press"})
    control = RosieBaseController(base)
    polls, moved = 0, []

    poll = device.pose_device.poll

    def paced_poll():
        nonlocal polls
        polls += 1
        time.sleep(0.02)
        if polls <= 25:
            haptic.sample(handle(a2=5.0))
        elif polls == 26:
            moved.append(not np.allclose(wheel_velocity(base), 0.0))
            haptic.sample(handle(b4=PRESS))
        return poll()

    device.pose_device.poll = paced_poll
    run([control], device, log_dir=tmp_path)

    assert moved == [True], "the joystick drove the wheels"
    assert not base.running and not haptic.running, "quit stopped the base and the haptic"
    assert np.allclose(base.group.get_next_feedback().velocity_command, 0.0), "the wheels were told to stop"


def test_main_reads_the_axes_from_the_haptic_config_and_drives_without_an_arm(monkeypatch):
    import kits.rosie.rosie_base as rosie
    import kits.rosie.rosie_haptic_control as demo

    calls = {}
    pose_device = SimpleNamespace()
    monkeypatch.setattr(demo.hebi, "Lookup", lambda: "lookup")
    monkeypatch.setattr(demo, "open_haptic_device", lambda path, lookup, obstacles: pose_device)
    monkeypatch.setattr(rosie, "setup_base", lambda lookup, family: calls.setdefault("family", family))
    monkeypatch.setattr(rosie, "RosieBaseController", lambda wheels: "base control")
    monkeypatch.setattr(rosie, "setup_arm", lambda cfg, lookup: (None, None))
    monkeypatch.setattr(demo, "run", lambda controllers, device, log_dir: calls.update(controllers=controllers, device=device))
    with pytest.warns(UserWarning, match="Could not find arm"):
        main(["rosie-t.cfg.yaml", "haptic.cfg.yaml"])

    assert calls["family"] == "Rosie" and calls["controllers"] == ["base control"], "the base alone"
    device = calls["device"]
    assert device.pose_device is pose_device
    assert device.axes == OmniBaseAxes.from_config({"forward": "a1", "left": "-a2", "ccw": "a5"})


def arm_controller_kwargs(monkeypatch, argv):
    """The keywords main passes to create_arm_controller, with a found (fake) arm."""
    import kits.rosie.rosie_base as rosie
    import kits.rosie.rosie_haptic_control as demo

    calls = {}
    monkeypatch.setattr(demo.hebi, "Lookup", lambda: "lookup")
    monkeypatch.setattr(demo, "open_haptic_device", lambda path, lookup, obstacles: SimpleNamespace())
    monkeypatch.setattr(rosie, "setup_base", lambda lookup, family: None)
    monkeypatch.setattr(rosie, "RosieBaseController", lambda wheels: "base control")
    monkeypatch.setattr(rosie, "setup_arm", lambda cfg, lookup: (SimpleNamespace(update=lambda: True), None))
    monkeypatch.setattr(demo, "create_arm_controller", lambda arm, cfg, gripper, **kwargs: calls.update(cfg=cfg, kwargs=kwargs))
    monkeypatch.setattr(demo, "run", lambda controllers, device, log_dir: None)
    main(argv)
    return calls["cfg"], calls["kwargs"]


def test_main_moves_the_arm_one_to_one_with_the_haptic_trajectory_duration(monkeypatch):
    """Rosie's config scales the phone's motion down (xyz_scale) and slows its trajectories (delay_time);
    neither should apply to the haptic handle."""
    cfg, kwargs = arm_controller_kwargs(monkeypatch, ["rosie-t.cfg.yaml", "haptic.cfg.yaml"])

    assert cfg.user_data["xyz_scale"] != [1.0, 1.0, 1.0] and cfg.user_data["delay_time"] != 0.25, "the phone settings this overrides"
    assert kwargs["xyz_scale"] == 1.0
    assert kwargs["traj_duration"] == 0.25


def test_main_takes_the_handle_scale_from_the_haptic_config(monkeypatch, tmp_path):
    haptic_cfg = yaml.safe_load((CONFIG_DIR / "haptic.cfg.yaml").read_text())
    haptic_cfg["xyz_scale"] = [2.0, 2.0, 1.0]
    path = tmp_path / "haptic.cfg.yaml"
    path.write_text(yaml.safe_dump(haptic_cfg))

    _, kwargs = arm_controller_kwargs(monkeypatch, ["rosie-t.cfg.yaml", str(path)])

    assert kwargs["xyz_scale"] == [2.0, 2.0, 1.0]
