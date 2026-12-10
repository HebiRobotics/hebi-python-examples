"""Rosie (kits/rosie/rosie_base.py, rosie_arm_io_control.py): the omni base against imitated wheels, and its phone with a fake."""

import functools
import time
from types import SimpleNamespace

import numpy as np
import pytest
from conftest import unique_family

from kits.bases.omni_base import ChassisVelocity, OmniBase
from kits.common.input_device import InputDevice, run
from kits.common.mobile_io import compose_layout
from kits.common.state_machine import DisconnectedState
from kits.rosie.rosie_arm_io_control import LAYOUT_DIR, rosie_mobile_io
from kits.rosie.rosie_base import RosieBaseController, RosieBaseFaultState, RosieDriveState


@pytest.fixture
def base(imitation, monkeypatch):
    """Rosie's wheels, imitated. They report the M-stop as pressed, so the test sets ``base.test_mstop`` instead."""
    monkeypatch.setattr(OmniBase, "m_stopped", property(lambda self: getattr(self, "test_mstop", False)))
    family = unique_family("rosie")
    base = OmniBase(imitation([(family, name) for name in ("W1", "W2", "W3")])[family])
    yield base
    if base.running:
        base.stop()


def wait_until(condition, timeout=2.0):
    deadline = time.time() + timeout
    while not condition():
        if time.time() > deadline:
            return False
        time.sleep(0.02)
    return True


def wheel_velocity(base):
    with base.lock:
        return np.array(base.pending_command.velocity)


class FakeArmController:
    name = "Arm"

    def __init__(self):
        self.handlers = []
        self.inputs = []
        self.running = False

    def add_transition_handler(self, handler):
        self.handlers.append(handler)

    def start(self):
        self.running = True

    def stop(self):
        self.running = False

    def start_logging(self, directory, prefix):
        pass

    def receive_inputs(self, inputs):
        self.inputs.append(inputs)


def texts(m):
    return [args[0] for name, args in m.calls if name == "add_text"]


def record_layouts(m):
    """Records each layout sent; the fake's own record drops keyword arguments."""
    sent = []
    m.send_layout = lambda *, layout: sent.append(layout) or True
    return sent


def layout(name, text, color):
    """A layout file as the device sends it, with its status text and LED color."""
    import json

    return compose_layout(json.loads((LAYOUT_DIR / name).read_text(encoding="utf-8")), text, color)


def ui_commands(m):
    """Commands that would set up the UI in code instead of in the layout file."""
    names = ("resetUI", "set_button_label", "set_button_mode", "set_button_output", "set_axis_label", "set_snap")
    return [call for call in m.calls if call[0] in names]


def test_rosie_layouts_have_the_controls_the_device_reads():
    import json
    from pathlib import Path

    import kits.rosie.rosie_arm_io_control as rosie

    def channels(name):
        widgets = json.loads((Path(rosie.__file__).parent / "config" / "layouts" / name).read_text(encoding="utf-8"))
        return {c for w in widgets for c in w.get("channels", [])}

    base = {f"a{rosie.SIDE_JOY}", f"a{rosie.FORWARD_JOY}", f"a{rosie.TURN_JOY}", f"b{rosie.QUIT_DEMO_BTN}", "text1"}
    arm = {f"b{rosie.RESET_POSE_BTN}", f"b{rosie.ARM_LOCK_BTN}", f"b{rosie.GRIPPER_CLOSE_BTN}", f"a{rosie.AR_XYZ_SCALE_SLIDER}"}
    assert base <= channels("rosie_base.json") and not arm & channels("rosie_base.json")
    assert base | arm <= channels("rosie.json")


def test_rosie_base_without_an_arm_drives_until_quit(base, fake_mobile_io, tmp_path):
    m = fake_mobile_io
    m.axes[2] = 0.5  # forward
    sent = record_layouts(m)
    driven = []
    build = base.build_smooth_velocity_trajectory
    base.build_smooth_velocity_trajectory = lambda *args: driven.append(args[:3]) or build(*args)
    control = RosieBaseController(base)
    device = rosie_mobile_io(m, None)
    assert isinstance(device, InputDevice)

    polls = 0

    def update(timeout_ms=0):
        nonlocal polls
        polls += 1
        if polls == 3:
            m.press(b8=1)  # quit
        time.sleep(0.02)
        return True

    m.update = update
    run([control], device, log_dir=tmp_path)

    assert sent == [layout("rosie_base.json", "Robot Ready to Control", "green")]
    assert ui_commands(m) == [("resetUI", ())], "the layout file sets up the UI, which is reset when the demo stops"
    assert driven == [(0.125, -0.0, -0.0)] * 2, "each sample before the quit drives the base once"
    assert not base.running and list(tmp_path.iterdir()), "the base's thread has stopped, and it logged"
    assert np.allclose(base.group.get_next_feedback().velocity_command, 0.0), "the wheels were told to stop"
    assert texts(m) == ["Demo stopped."]


def test_rosie_base_ramps_to_a_stop_without_inputs_and_drives_again_when_they_return(base):
    control = RosieBaseController(base, input_timeout=0.3)
    control.start()
    control.receive_inputs(ChassisVelocity(0.0, 0.0, 1.0))
    assert wait_until(lambda: not np.allclose(wheel_velocity(base), 0.0)), "the base turns"

    assert wait_until(lambda: isinstance(control.state, DisconnectedState))
    assert wait_until(lambda: np.allclose(wheel_velocity(base), 0.0), timeout=0.5), "it ramps to a stop at once"

    control.receive_inputs(ChassisVelocity(0.5, 0.0, 0.0))
    assert wait_until(lambda: isinstance(control.state, RosieDriveState))
    control.receive_inputs(ChassisVelocity(0.5, 0.0, 0.0))
    assert wait_until(lambda: not np.allclose(wheel_velocity(base), 0.0)), "it drives again"
    control.stop()


def test_rosie_base_m_stop_drops_the_trajectory_until_released(base):
    control = RosieBaseController(base, input_timeout=None)
    control.start()
    control.receive_inputs(ChassisVelocity(0.5, 0.0, 0.0))
    assert wait_until(lambda: not np.allclose(wheel_velocity(base), 0.0))

    base.test_mstop = True
    assert wait_until(lambda: isinstance(control.state, RosieBaseFaultState))
    assert base.chassis_traj is None, "nothing is driven to on release"
    assert wait_until(lambda: np.all(wheel_velocity(base) == 0.0))

    base.test_mstop = False
    assert wait_until(lambda: isinstance(control.state, RosieDriveState))
    assert np.all(wheel_velocity(base) == 0.0), "released, it waits for the next sample"
    control.stop()


def test_rosie_arm_inputs_follow_the_lock_button(fake_mobile_io):
    m = fake_mobile_io
    sent = record_layouts(m)
    arm = FakeArmController()
    device = rosie_mobile_io(m, arm)
    device.attach([SimpleNamespace(), arm])
    assert len(arm.handlers) == 2, "status and Clear Fault label"
    device.start()
    assert texts(m) == [], "the arm's states set the text"
    assert sent == [layout("rosie.json", "", "yellow")]
    assert ui_commands(m) == [], "the layout file sets up the UI"

    m.axes[4] = 0.0  # XYZ scale slider, in [-1, 1]
    _, arm_inputs = device.poll()
    assert not arm_inputs.active and arm_inputs.xyz_scaling == 0.5

    m.press(b5=1)  # lock button: unlock
    m.axes[4] = 1.0
    _, arm_inputs = device.poll()
    assert arm_inputs.active
    assert arm_inputs.xyz_scaling == 0.5, "the slider is only read while locked"
    assert ("set_axis_value", (4, 0.0)) in m.calls, "the slider is held where it was while unlocked"
    assert ui_commands(m) == []


def test_rosie_status_says_the_scale_is_locked_while_the_arm_follows(fake_mobile_io):
    from kits.arms.pose_teleop import PoseIdleState, PoseTeleopState

    m = fake_mobile_io
    record_layouts(m)
    arm = FakeArmController()
    device = rosie_mobile_io(m, arm)
    device.start()

    def enter(state_cls):
        for handler in arm.handlers:
            handler(arm, state_cls(arm))
        device.flush()

    enter(PoseTeleopState)
    assert texts(m)[-1] == "Arm active\nXYZ scale is locked"
    enter(PoseIdleState)
    assert texts(m)[-1] == "Robot Ready to Control"


def test_rosie_runs_without_an_arm_it_cannot_find(monkeypatch):
    """No arm modules: setup_arm gives up after its attempts, so the demo drives the base alone."""
    from kits.common.state_machine import wait_for
    from kits.rosie import rosie_utils

    monkeypatch.setattr(rosie_utils, "wait_for", functools.partial(wait_for, period=0.0))
    looked = []
    lookup = SimpleNamespace(get_group_from_names=lambda families, names: looked.append(names))
    cfg = SimpleNamespace(families=["Rosie"], names=["J1_base", "J2_shoulder"])
    assert rosie_utils.setup_arm(cfg, lookup, attempts=3) == (None, None)
    assert len(looked) == 3
