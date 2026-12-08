"""Treaded base controller (kits/tready/treaded_base_core.py) against an imitated Tready, plus Mobile IO parsing."""

import json
import time
from types import SimpleNamespace

import numpy as np
import pytest
from conftest import unique_family
from tready_support import CONFIG_DIR, FakeTablet, assert_no_motion, copy_layout, poll_updater

TREADY_NAMES = [f"T{n + 1}_J2_track" for n in range(4)] + [f"T{n + 1}_J1_flipper" for n in range(4)]


@pytest.fixture
def base_control(imitation, monkeypatch):
    from kits.tready.treaded_base_core import TreadedBase, TreadedBaseConfig, TreadedBaseControl

    family = unique_family("tready")
    group = imitation([(family, name) for name in TREADY_NAMES])[family]
    config = TreadedBaseConfig(
        hrdf_file=str(CONFIG_DIR / "hrdf" / "Tready.hrdf"),
        gains_file=str(CONFIG_DIR / "gains" / "smart-tready-gains.xml"),
        wheel_diameter=0.125,
        wheel_base=0.285,
        torso_torque_scale=2.5,
        torque_mode_max=25,
    )
    base = TreadedBase(config, group, chassis_ramp_time=0.5, flipper_ramp_time=0.1)
    # Imitated modules report the M-stop as pressed; drive it from the test instead.
    base.test_mstop = False
    monkeypatch.setattr(TreadedBase, "mstop_pressed", property(lambda self: self.test_mstop))
    return TreadedBaseControl(base, max_base_speed=0.25)


def run(ctrl, seconds, make_input):
    """Main-loop stand-in, as in kits/tready/tready.py. make_input() -> TreadyInputs or None (no Mobile IO sample)."""
    from kits.tready.tready import update_inputs

    deadline = time.time() + seconds
    while time.time() < deadline:
        inputs = make_input()
        ctrl.update(time.time(), None if inputs is None else update_inputs(inputs))
        ctrl.send()


def to_teleop(ctrl):
    from kits.tready.treaded_base_core import TreadyControlState, TreadyInputs

    run(ctrl, 0.5, lambda: TreadyInputs(override_startup=True))
    assert ctrl.state is TreadyControlState.TELEOP, ctrl.state


def test_disconnect_stops_the_base(base_control):
    """A9: with no Mobile IO input, update() returned before base.update(), so the last wheel velocity kept being sent."""
    from kits.tready.treaded_base_core import ChassisVelocity, TreadyControlState, TreadyInputs

    ctrl, base = base_control, base_control.base
    to_teleop(ctrl)
    run(ctrl, 1.0, lambda: TreadyInputs(base_motion=ChassisVelocity(1.0, 0.0)))
    assert np.any(np.abs(base.wheel_cmd.velocity) > 0.1), "test precondition: base is driving"

    run(ctrl, 1.5, lambda: None)
    assert ctrl.state is TreadyControlState.DISCONNECTED
    assert np.allclose(base.wheel_cmd.velocity, 0.0)
    assert np.allclose(base.flipper_cmd.velocity, 0.0)


def test_estop_leaves_no_position_target(base_control):
    """A9: E-stop kept the last flipper position command; modules drive back to it when the M-stop is released."""
    from kits.tready.treaded_base_core import ChassisVelocity, TreadyControlState, TreadyInputs

    ctrl, base = base_control, base_control.base
    to_teleop(ctrl)
    run(ctrl, 0.5, lambda: TreadyInputs(base_motion=ChassisVelocity(1.0, 0.0)))

    base.test_mstop = True
    run(ctrl, 0.2, lambda: TreadyInputs())
    assert ctrl.state is TreadyControlState.EMERGENCY_STOP
    assert np.all(np.isnan(base.flipper_cmd.position))
    assert np.allclose(base.wheel_cmd.velocity, 0.0)


def test_mstop_during_disconnect_recovers(base_control):
    """A10: prev_state could become an error state, so ESTOP and DISCONNECTED handed control back and forth forever."""
    from kits.tready.treaded_base_core import TreadyControlState, TreadyInputs

    ctrl, base = base_control, base_control.base
    to_teleop(ctrl)
    run(ctrl, 1.5, lambda: None)
    assert ctrl.state is TreadyControlState.DISCONNECTED

    base.test_mstop = True
    run(ctrl, 0.2, lambda: None)
    assert ctrl.state is TreadyControlState.EMERGENCY_STOP

    base.test_mstop = False
    run(ctrl, 0.5, lambda: TreadyInputs())
    assert ctrl.state is TreadyControlState.TELEOP


def test_reconnect_does_not_restart_homing(base_control):
    """A10: reconnecting re-ran the previous state's entry action (here, a new homing move)."""
    from kits.tready.treaded_base_core import TreadyControlState, TreadyInputs

    ctrl = base_control
    to_teleop(ctrl)
    ctrl.update(time.time(), None)
    from kits.tready.tready import update_inputs

    ctrl.update(time.time(), update_inputs(TreadyInputs(home=True)))
    assert ctrl.state is TreadyControlState.HOMING

    run(ctrl, 1.5, lambda: None)
    assert ctrl.state is TreadyControlState.DISCONNECTED
    run(ctrl, 0.1, lambda: TreadyInputs())
    assert ctrl.state is TreadyControlState.TELEOP


def test_torque_toggle_handled_on_reset_sample(fake_mobile_io):
    """A12: update_drive_mode returned on the reset button before handling a torque-button toggle in the same sample."""
    from kits.tready.mobile_io_manager import update_drive_mode

    fake_mobile_io.press(b1=1, b2=1)
    update_drive_mode(fake_mobile_io)
    assert any(name == "set_snap" for name, _ in fake_mobile_io.calls)


def test_base_pose_with_nan_orientation():
    """A14: a NaN IMU quaternion (no orientation yet) made Rotation.from_quat raise inside the control loop."""
    import hebi

    from kits.tready.treaded_base_core import TreadedBase

    stub = SimpleNamespace(
        fbk=SimpleNamespace(position=np.zeros(8), orientation=np.full((8, 4), np.nan)),
        robot_model=hebi.robot_model.import_from_hrdf(str(CONFIG_DIR / "hrdf" / "Tready.hrdf")),
    )
    rpy = TreadedBase.pose.fget(stub)
    assert np.all(np.isfinite(rpy))


def moves(inputs):
    base, arm = inputs
    return bool(base.base_motion.x or base.base_motion.rz or np.any(arm.delta_rot_xyz))


@pytest.mark.parametrize("pause", ["Disconnected", "TreadyEStopState"])
@pytest.mark.parametrize("layout", ["arm.json", "drive.json"])
def test_resume_keeps_the_layout_being_used(demo, pause, layout):
    """A dropout flipped the tablet from the arm layout to the driving layout under the operator's fingers."""
    if layout == "arm.json":
        demo.to_arm()
    demo.tablet.sent.clear()
    demo.enter(pause)
    demo.poll()
    demo.enter("TreadyTeleopState")
    demo.poll()
    assert demo.showing == layout
    assert demo.tablet.layouts() == [layout]  # still re-sent, in case the app lost it


def test_every_layout_sets_the_led_itself(demo):
    """The LED border was lost when switching between Drive and Arm: a new layout clears it."""
    demo.poll()
    for _ in range(2):
        demo.tablet.sent.clear()
        demo.tablet.colors.clear()
        demo.tap_switch()
        assert demo.tablet.colors == [["green"]]
        assert not any(kind == "led" for kind, _ in demo.tablet.sent), "no separate LED command"


def test_color_change_without_a_new_layout_is_sent(demo):
    demo.poll()
    demo.tablet.sent.clear()
    demo.updater.color = "red"
    demo.poll()
    assert [value for kind, value in demo.tablet.sent if kind == "led"] == ["red"]


def test_compose_layout_leaves_the_loaded_layout_alone():
    from kits.tready.mobile_io_manager import compose_layout

    for path in sorted((CONFIG_DIR / "layouts").glob("*.json")):
        loaded = json.loads(path.read_text(encoding="utf-8"))
        original = json.dumps(loaded)
        sent = compose_layout(loaded, "status", "blue")
        assert json.dumps(loaded) == original, path.name
        assert [w["parameters"]["text"] for w in sent if w["type"] == "text display"] == [["status"]], path.name
        assert sent[0]["type"] == "led" and sent[0]["parameters"] == {"color": "blue"}
        assert len({w["id"] for w in sent}) == len(sent), f"{path.name}: widget ids must be unique"
    # A layout file with its own LED widget gets one, with the current color
    again = compose_layout(sent, "status", "red")
    assert [w["parameters"]["color"] for w in again if w["type"] == "led"] == ["red"]


def test_status_text_is_sent_inside_the_layout(demo):
    demo.poll()
    demo.tablet.sent.clear()
    demo.tablet.texts.clear()
    demo.updater.voltage = 33.0
    demo.enter("TreadyTeleopState")
    demo.poll()
    assert demo.tablet.texts == ["Battery: 33.00V\nBase: Robot Ready to Control"]
    # Not appended again afterwards, which would take another two sends
    assert [kind for kind, _ in demo.tablet.sent] == ["layout"]
    # The loaded layout isn't modified, and later changes are still sent
    assert all(
        w["parameters"]["text"] == [""] for w in demo.updater._layout_widgets[demo.updater.active_key] if w["type"] == "text display"
    )
    demo.tablet.sent.clear()
    demo.updater.voltage = 32.5
    demo.poll()
    assert len(demo.tablet.sent) == 4, "LED, clear text, add text"


def test_layout_axes_are_its_widgets_axis_channels():
    from kits.tready.mobile_io_manager import layout_axes

    widgets = [
        {"type": "button", "channels": ["b2"], "parameters": {}},
        {"type": "joystick", "channels": ["a1", "a2"], "parameters": {}},
        {"type": "slider", "channels": ["a3"], "parameters": {"snap": 0}},
        {"type": "text display", "channels": ["text1"], "parameters": {}},
    ]
    assert layout_axes(widgets) == [1, 2, 3]


def test_unconfirmed_layout_holds_and_is_retried(demo):
    """The parser switched even if the tablet never got the layout, so the Rotate stick could drive the base."""
    demo.poll()
    demo.tablet.press(b3=1)
    demo.poll()
    demo.tablet.press(b3=0)
    demo.poll()
    demo.tablet.confirms = False
    demo.tablet.sent.clear()
    demo.tablet.axes.update({1: 1.0, 2: 1.0})
    for _ in range(20):
        assert_no_motion(demo.poll())
    assert demo.tablet.layouts() == ["arm.json"], "retries are rate limited"
    demo.poll(dt=demo.updater.LAYOUT_RETRY_S)
    assert demo.tablet.layouts() == ["arm.json"] * 2
    assert demo.showing == "drive.json"
    demo.tablet.press(b8=1)
    assert demo.poll()[0].quit, "Quit works while holding"
    demo.tablet.press(b8=0)
    demo.tablet.confirms = True
    demo.poll(dt=demo.updater.LAYOUT_RETRY_S)
    assert demo.showing == "arm.json"


def test_layout_is_not_sent_while_the_tablet_is_gone(demo):
    demo.poll()
    demo.tablet.online = False
    demo.poll()
    demo.tablet.sent.clear()
    demo.enter("TreadyTeleopState")
    assert demo.poll() is None
    assert demo.tablet.layouts() == []
    demo.tablet.online = True
    demo.poll()
    demo.poll()
    assert demo.tablet.layouts() == ["drive.json"]


@pytest.mark.parametrize("layout", ["arm.json", "drive.json"])
def test_a_dropout_keeps_the_layout(demo, layout):
    demo.poll()
    if layout == "arm.json":
        demo.to_arm()
    demo.tablet.axes[2] = 1.0  # Drive on one layout, Rotate on the other
    demo.tablet.online = False
    demo.poll()
    demo.poll(dt=1.5)
    demo.enter("Disconnected")
    demo.tablet.online = True
    demo.poll()
    demo.enter("TreadyTeleopState")
    assert moves(demo.poll()) and demo.showing == layout


def test_a_sample_with_nan_axes_does_nothing(demo):
    """The first sample after a layout change can still be from the previous layout, with NaN on axes it lacked."""
    demo.poll()
    demo.to_arm()
    demo.tablet.axes.update({1: 1.0, 2: float("nan")})
    assert_no_motion(demo.poll())
    demo.tablet.axes[2] = 0.0
    assert moves(demo.poll())


@pytest.mark.parametrize("layout", ["drive.json", "arm.json"])
def test_layouts_switch_when_the_button_is_released(demo, layout):
    """Nothing is sent until the button is lifted."""
    if layout == "arm.json":
        demo.to_arm()
    demo.tablet.sent.clear()
    demo.tablet.press(b3=1)
    for _ in range(5):
        demo.poll(dt=0.3)
    assert demo.showing == layout and demo.tablet.layouts() == []
    demo.tablet.press(b3=0)
    demo.poll()
    demo.poll()
    assert demo.showing != layout and demo.tablet.layouts() == [demo.showing]


def fake_base_controller():
    calls = {"flippers": [], "chassis": [], "transitions": []}
    base = SimpleNamespace(
        flipper_sign=np.array([-1, 1, 1, -1]),
        flipper_ramp_time=0.1,
        chassis_ramp_time=0.5,
        set_flipper_trajectory=lambda t, p=None, v=None: calls["flippers"].append(np.array(v)),
        set_chassis_vel_trajectory=lambda t, v: calls["chassis"].append(np.array(v)),
    )
    controller = SimpleNamespace(
        base=base,
        flipper_vel_scale=1.0,
        max_base_speed=0.25,
        max_chassis_rotation_vel=1.0,
        transition_to=lambda state: calls["transitions"].append(type(state).__name__),
    )
    return controller, calls


def held_base_input(demo):
    """What the updater sends the base while a layout is unconfirmed, with every stick pushed over."""
    demo.tablet.confirms = False
    demo.tablet.axes.update({i: 1.0 for i in range(1, 9)})
    demo.enter("TreadyTeleopState")
    return demo.poll()[0]


def test_base_held_input_commands_no_motion(demo):
    from kits.tready.treaded_base import TreadyTeleopState

    controller, calls = fake_base_controller()
    TreadyTeleopState(controller).receive_inputs(0.0, held_base_input(demo))
    assert calls["transitions"] == []
    assert not np.any(calls["flippers"][-1]) and not np.any(calls["chassis"][-1])


def test_a_hold_in_torque_mode_ends_with_the_layout_sent_again(demo):
    """While a layout is unconfirmed the parser misses Torque being turned off, leaving the sliders free: the held
    input leaves torque mode, which re-enters Teleop and so sends the layout again."""
    from kits.tready.treaded_base import TreadyCompliantFlippersState, TreadyTeleopState

    controller, calls = fake_base_controller()
    held = held_base_input(demo)
    demo.tablet.confirms = True
    demo.poll(dt=1.0)
    TreadyCompliantFlippersState.receive_inputs(SimpleNamespace(controller=controller), 0.0, held)
    assert calls["transitions"] == ["TreadyTeleopState"]
    demo.tablet.sent.clear()
    demo.updater.base_transition_handler(SimpleNamespace(), TreadyTeleopState(controller))
    demo.poll()
    assert demo.tablet.layouts() == ["drive.json"]


@pytest.mark.parametrize("path", sorted((CONFIG_DIR / "layouts").glob("*.json")), ids=lambda p: p.stem)
def test_every_layout_has_quit(path):
    """The demos give the updater button 8 as Quit."""
    widgets = json.loads(path.read_text(encoding="utf-8"))
    assert any(w["type"] == "button" and w["channels"] == ["b8"] for w in widgets)


def test_a_drive_only_demo_gets_the_hold_without_writing_any(monkeypatch, tmp_path):
    from kits.tready import mobile_io_manager as mm
    from kits.tready.treaded_base import TreadyTeleopState

    tablet, parsed = FakeTablet(), []
    layout = copy_layout(tmp_path, "drive.json", "TreadwardDriveController.json")
    updater = mm.MobileIOUpdater(tablet.m, {TreadyTeleopState: (layout, lambda m: parsed.append(1) or ("parsed",))}, quit_button=8)
    updater.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    tablet.confirms = False
    # Before any layout is confirmed there is nothing to send: base inputs would end its startup state
    assert poll_updater(updater, tablet.m) is None
    tablet.confirms = True
    updater._retry_at = 0.0
    tablet.axes[2] = float("nan")
    (held,) = poll_updater(updater, tablet.m)
    assert held.base_motion.x == 0 and not held.quit and parsed == []
    tablet.buttons[8] = 1
    assert poll_updater(updater, tablet.m)[0].quit
    tablet.buttons[8], tablet.axes[2] = 0, 0.0
    assert poll_updater(updater, tablet.m) == ("parsed",)
