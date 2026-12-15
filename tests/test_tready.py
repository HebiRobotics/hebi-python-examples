"""Threaded treaded base (kits/tready/treaded_base*.py) against an imitated Tready, with the real TreadyMobileIO."""

import json
import time
from types import SimpleNamespace

import hebi
import numpy as np
import pytest
from conftest import unique_family
from tready_support import CONFIG_DIR, FakeTablet, assert_no_motion, copy_layout

from kits.common.mobile_io import LayoutConfig


@pytest.fixture
def tready(imitation, fake_mobile_io, monkeypatch):
    """A TreadedBaseController wired to a TreadyMobileIO, not started. Yields (controller, device, fake mobile io)."""
    from kits.tready import treaded_base_core as tb
    from kits.tready.treaded_base_core import (
        TreadedBase,
        TreadedBaseController,
        TreadyEStopState,
        TreadyExitState,
    )
    from kits.tready.tready_mobile_io import (
        TreadyMobileIO,
        drive_inputs,
        startup_inputs,
        with_payloads,
    )

    cfg = hebi.config.load_config(str(CONFIG_DIR / "tready.cfg.yaml"))
    family = unique_family("tready")
    cfg.families = [family]
    imitation([(family, name) for name in cfg.names])

    # Imitated modules report the M-stop as pressed; drive it from the test instead.
    monkeypatch.setattr(
        TreadedBase,
        "m_stopped",
        property(lambda self: getattr(self, "test_mstop", False)),
    )
    base = TreadedBase.from_config(cfg)
    ctrl = TreadedBaseController(
        base,
        tb.TreadyInitialState,
        TreadyEStopState,
        TreadyExitState,
        max_base_speed=0.25,
    )

    device = TreadyMobileIO(
        fake_mobile_io,
        {
            tb.TreadyStartupState: LayoutConfig(
                CONFIG_DIR / "layouts" / "TreadwardStartupController.json",
                with_payloads(startup_inputs),
            ),
            tb.TreadyTeleopState: LayoutConfig(
                CONFIG_DIR / "layouts" / "TreadwardDriveController.json",
                with_payloads(drive_inputs),
            ),
        },
        quit_button=8,
    )
    ctrl._transition_handlers.append(device.base_transition_handler)
    ctrl._update_handlers.append(device.update_voltage_reading)
    ctrl._update_handlers.append(device.update_torque_mode)
    ctrl._update_handlers.append(device.update_startup_msg_base)
    yield ctrl, device, fake_mobile_io
    if base.running:
        base.stop()


def pump(ctrl, device, m, seconds, feed=True):
    """Main-loop stand-in: poll the device and forward base inputs (feed=False simulates a Mobile IO dropout)."""
    deadline = time.time() + seconds
    while time.time() < deadline:
        if feed:
            inputs = device.poll(0.0)
            if inputs is not None:
                ctrl.receive_inputs(inputs[0])
        time.sleep(0.02)


def wait_for(ctrl, device, m, cls, timeout=5.0, feed=True):
    deadline = time.time() + timeout
    while time.time() < deadline and not isinstance(ctrl.state, cls):
        pump(ctrl, device, m, 0.05, feed)
    return isinstance(ctrl.state, cls)


def test_startup_layout_is_sent(tready):
    """B1: the base thread started in the constructor, before handlers were registered, so the
    Initial -> Startup transition was missed and the startup layout never sent (demo stuck)."""
    from kits.tready import treaded_base_core as tb

    ctrl, device, m = tready
    assert not ctrl.base.running, "constructor must not start the control thread"
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState), ctrl.state
    assert any(name == "send_layout" for name, _ in m.calls), "startup layout never sent"


def test_mobile_io_only_used_from_main_thread(tready):
    """B3: handlers on the base thread called the Mobile IO directly (including a blocking send_layout)."""
    from kits.tready import treaded_base_core as tb

    ctrl, device, m = tready
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState)
    pump(ctrl, device, m, 0.3)
    assert m.calls, "test precondition: the device used the Mobile IO"
    assert set(m.call_threads) == {"MainThread"}, set(m.call_threads)


def test_reconnect_does_not_restart_homing(tready, monkeypatch):
    """B5: reconnecting re-ran the interrupted state's on_enter, restarting the homing move."""
    from kits.common.state_machine import DisconnectedState as TreadyDisconnectedState
    from kits.tready import treaded_base_core as tb

    ctrl, device, m = tready
    homes = []
    original_home = ctrl.base.home
    monkeypatch.setattr(ctrl.base, "home", lambda *a, **k: (homes.append(1), original_home(*a, **k)))
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState)

    m.press(b1=1)  # home
    assert wait_for(ctrl, device, m, tb.TreadyHomingState, timeout=2)
    m.press(b1=0)
    assert wait_for(ctrl, device, m, TreadyDisconnectedState, timeout=3, feed=False)
    pump(ctrl, device, m, 0.3)
    assert not isinstance(ctrl.state, TreadyDisconnectedState)
    assert len(homes) == 1, f"homing started {len(homes)} times"


def test_estop_drops_targets(tready):
    """B6: E-stop held the flipper position from when it was pressed; modules drive back to it on release."""
    from kits.tready import treaded_base_core as tb
    from kits.tready.treaded_base_core import TreadyEStopState

    ctrl, device, m = tready
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState)
    ctrl.base.test_mstop = True
    assert wait_for(ctrl, device, m, TreadyEStopState, timeout=2)
    assert ctrl.base.flipper_traj is None and ctrl.base.chassis_traj is None


def test_disconnect_stops_the_base(tready):
    """A9: with no Mobile IO input the last wheel velocity kept being sent, so the base kept driving."""
    from kits.common.state_machine import DisconnectedState as TreadyDisconnectedState
    from kits.tready import treaded_base_core as tb

    ctrl, device, m = tready
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState)
    m.axes[2] = 1.0  # drive forward (left pad up/down)
    pump(ctrl, device, m, 1.0)
    with ctrl.base.lock:
        assert np.any(np.abs(ctrl.base.wheel_cmd.velocity) > 0.1), "test precondition: base is driving"

    assert wait_for(ctrl, device, m, TreadyDisconnectedState, timeout=3, feed=False)
    pump(ctrl, device, m, 0.5, feed=False)
    with ctrl.base.lock:
        assert np.allclose(ctrl.base.wheel_cmd.velocity, 0.0)
        assert np.allclose(ctrl.base.flipper_cmd.velocity, 0.0)


def test_estop_released_resumes_teleop(tready):
    """Releasing the M-stop returns to the state the E-stop interrupted, without any Mobile IO reconnect."""
    from kits.tready import treaded_base_core as tb
    from kits.tready.treaded_base_core import TreadyEStopState

    ctrl, device, m = tready
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState)
    ctrl.base.test_mstop = True
    assert wait_for(ctrl, device, m, TreadyEStopState, timeout=2)

    ctrl.base.test_mstop = False
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState, timeout=2), ctrl.state


def test_mstop_during_disconnect_recovers(tready):
    """A10: ESTOP and DISCONNECTED handed control back and forth forever, never returning to the interrupted state."""
    from kits.common.state_machine import DisconnectedState as TreadyDisconnectedState
    from kits.tready import treaded_base_core as tb
    from kits.tready.treaded_base_core import TreadyEStopState

    ctrl, device, m = tready
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState)
    assert wait_for(ctrl, device, m, TreadyDisconnectedState, timeout=3, feed=False)

    ctrl.base.test_mstop = True
    assert wait_for(ctrl, device, m, TreadyEStopState, timeout=2, feed=False)

    ctrl.base.test_mstop = False
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState, timeout=3), ctrl.state


def test_compliant_mode_labels_are_sent(tready):
    """B7: compliant mode's update handler read torque_labels_changed before any input set it (fault), and
    two inputs between control ticks could hide a label change."""
    from kits.tready import treaded_base_core as tb

    ctrl, device, m = tready
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState)
    m.press(b2=1)  # torque mode
    assert wait_for(ctrl, device, m, tb.TreadyCompliantFlippersState, timeout=2), ctrl.state
    pump(ctrl, device, m, 0.3)
    assert isinstance(ctrl.state, tb.TreadyCompliantFlippersState), "compliant state faulted"
    assert any(name == "set_axis_label" and "Max" in str(args) for name, args in m.calls)


def test_stow_stops_driving(tready):
    """B10: Deployed applied the stow sample's joystick velocity, and Stowing never updates the chassis."""
    from kits.tready import treaded_base_core as tb
    from kits.tready.treaded_base_core import ChassisVelocity, TreadyInputs

    ctrl, device, m = tready
    ctrl.start()
    assert wait_for(ctrl, device, m, tb.TreadyTeleopState)
    with ctrl.base.lock:
        ctrl._transition_to(tb.TreadyDeployedState(ctrl))
    ctrl.receive_inputs(TreadyInputs(stow=True, stow_safe=False, base_motion=ChassisVelocity(1.0, 0.0)))
    # The input only records the request; the transition happens on the next control tick.
    deadline = time.time() + 2.0
    while time.time() < deadline and not isinstance(ctrl.state, tb.TreadyStowingState):
        time.sleep(0.02)
    assert isinstance(ctrl.state, tb.TreadyStowingState)
    velocity = ctrl.base.chassis_traj.get_state(ctrl.base.chassis_traj.end_time)[1]
    assert np.allclose(velocity, 0.0), velocity


def test_base_pose_with_nan_orientation():
    """A NaN IMU quaternion (no orientation yet) made Rotation.from_quat raise in torque mode."""
    from kits.tready.treaded_base_core import TreadedBase

    stub = SimpleNamespace(
        last_feedback=SimpleNamespace(position=np.zeros(8), orientation=np.full((8, 4), np.nan)),
        robot_model=hebi.robot_model.import_from_hrdf(str(CONFIG_DIR / "hrdf" / "Tready.hrdf")),
    )
    assert np.all(np.isfinite(TreadedBase.pose.fget(stub)))


@pytest.mark.parametrize(
    "voltage, expected",
    [
        (0.0, "Battery: 0.00V"),
        (33.5, "Battery: 33.50V"),
        (31.5, "Low Battery: 31.50V"),
        (30.5, "CHARGE NOW! 30.50V"),
    ],
)
def test_mobile_io_shows_low_battery(fake_mobile_io, voltage, expected):
    """0 V is "no reading yet", not a dead battery."""
    from kits.tready.tready_mobile_io import TreadyMobileIO

    device = TreadyMobileIO(fake_mobile_io, {}, quit_button=8)
    device.voltage = voltage
    device.flush()
    texts = [args[0] for name, args in fake_mobile_io.calls if name == "add_text"]
    assert texts and texts[-1].startswith(expected)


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
    demo.device.color = "red"
    demo.poll()
    assert [value for kind, value in demo.tablet.sent if kind == "led"] == ["red"]


def test_compose_layout_leaves_the_loaded_layout_alone():
    from kits.common.mobile_io import compose_layout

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
    demo.device.voltage = 33.0
    demo.enter("TreadyTeleopState")
    demo.poll()
    assert demo.tablet.texts == ["Battery: 33.00V\nBase: Robot Ready to Control"]
    # Not appended again afterwards, which would take another two sends
    assert [kind for kind, _ in demo.tablet.sent] == ["layout"]
    # The loaded layout isn't modified, and later changes are still sent
    assert all(
        w["parameters"]["text"] == [""] for w in demo.device.layout_configs[demo.device.active_key].widgets if w["type"] == "text display"
    )
    demo.tablet.sent.clear()
    demo.device.voltage = 32.5
    demo.poll()
    assert len(demo.tablet.sent) == 4, "LED, clear text, add text"


def test_layout_axes_are_its_widgets_axis_channels(tmp_path):
    import json

    from kits.common.mobile_io import LayoutConfig

    widgets = [
        {"type": "button", "channels": ["b2"], "parameters": {}},
        {"type": "joystick", "channels": ["a1", "a2"], "parameters": {}},
        {"type": "slider", "channels": ["a3"], "parameters": {"snap": 0}},
        {"type": "text display", "channels": ["text1"], "parameters": {}},
    ]
    path = tmp_path / "layout.json"
    path.write_text(json.dumps(widgets))
    assert LayoutConfig(path, lambda m: None).axes == [1, 2, 3]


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
    demo.poll(dt=demo.device.LAYOUT_RETRY_S)
    assert demo.tablet.layouts() == ["arm.json"] * 2
    assert demo.showing == "drive.json"
    demo.tablet.press(b8=1)
    assert demo.poll() is None and demo.device.quit_requested, "Quit works while holding"
    demo.tablet.press(b8=0)
    demo.tablet.confirms = True
    demo.poll(dt=demo.device.LAYOUT_RETRY_S)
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


def test_quit_is_the_demos_button(tmp_path):
    """Quit isn't always button 8: the device reads the one the demo gives it, also while a layout is unconfirmed."""
    from kits.tready import tready_mobile_io as mm
    from kits.tready.treaded_base_core import TreadyTeleopState

    tablet = FakeTablet()
    layout = copy_layout(tmp_path, "drive.json", "TreadwardDriveController.json")
    device = mm.TreadyMobileIO(tablet.m, {TreadyTeleopState: LayoutConfig(layout, lambda m: ("parsed",))}, quit_button=5)
    device.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    assert device.poll(0.0) == ("parsed",)
    tablet.confirms = False
    device.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    tablet.buttons[8] = 1
    assert device.poll(0.0)[0] is not None and not device.quit_requested
    tablet.buttons[5] = 1
    assert device.poll(0.0) is None and device.quit_requested


def test_no_controller_gets_inputs_until_the_first_layout_is_confirmed(tmp_path):
    """Before the first layout is confirmed, nothing is sent, payloads included; a later unconfirmed layout sends idle inputs."""
    from kits.tready import tready_mobile_io as mm
    from kits.tready.treaded_base_core import TreadyTeleopState
    from kits.tready.treaded_base_core import TreadyInputs

    tablet = FakeTablet()
    tablet.confirms = False
    layout = copy_layout(tmp_path, "drive.json", "TreadwardDriveController.json")
    device = mm.TreadyMobileIO(
        tablet.m,
        {TreadyTeleopState: LayoutConfig(layout, lambda m: ("base", "arm"))},
        quit_button=8,
        other_idle_inputs=("arm idle",),
    )
    assert device.poll(0.0) is None, "no layout chosen yet"
    device.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    assert device.poll(0.0) is None, "the first layout is sent but not confirmed"

    tablet.confirms = True
    device._retry_at = 0.0
    assert device.poll(0.0) == ("base", "arm")

    tablet.confirms = False
    device.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    base, arm = device.poll(0.0)
    assert isinstance(base, TreadyInputs) and arm == "arm idle", "after the first layout, an unconfirmed one sends idle inputs"


def test_tready_mobile_io_status_is_the_battery_then_the_base_and_payload_lines(
    tmp_path,
):
    from kits.tready import tready_mobile_io as mm
    from kits.tready.treaded_base_core import TreadyTeleopState
    from kits.tready.treaded_base_core import TreadyInputs

    tablet = FakeTablet()
    layout = copy_layout(tmp_path, "drive.json", "TreadwardDriveController.json")
    device = mm.TreadyMobileIO(
        tablet.m,
        {TreadyTeleopState: LayoutConfig(layout, lambda m: (TreadyInputs(),))},
        quit_button=8,
    )
    device.voltage = 31.5
    device.set_status("Deploying", "blue", line="Payload")
    device.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    assert device._status() == (
        "Low Battery: 31.50V\nBase: Robot Ready to Control\nPayload: Deploying",
        "green",
    )
    device.close()
    assert device._status() == ("Low Battery: 31.50V\nDemo stopped.", "red")


def test_tready_mobile_io_is_an_input_device(tmp_path):
    """run() attaches the device to the base and the payloads, and stops on the quit button."""
    from kits.common.input_device import InputDevice
    from kits.tready import tready_mobile_io as mm
    from kits.tready.treaded_base_core import TreadyTeleopState
    from kits.tready.treaded_base_core import TreadyInputs

    tablet = FakeTablet()
    layout = copy_layout(tmp_path, "drive.json", "TreadwardDriveController.json")
    device = mm.TreadyMobileIO(
        tablet.m,
        {TreadyTeleopState: LayoutConfig(layout, lambda m: (TreadyInputs(), "arm"))},
        quit_button=8,
    )
    assert isinstance(device, InputDevice)

    def fake_controller():
        c = SimpleNamespace(transition_handlers=[], update_handlers=[])
        c.add_transition_handler = c.transition_handlers.append
        c.add_update_handler = c.update_handlers.append
        return c

    base, arm = fake_controller(), fake_controller()
    device.attach([base, arm])
    assert base.transition_handlers == [device.base_transition_handler] and len(base.update_handlers) == 3
    assert arm.transition_handlers == [device.layout_transition_handler] and arm.update_handlers == []

    device.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    assert device.poll(0.0)[1] == "arm" and not device.quit_requested
    tablet.buttons[8] = 1
    assert device.poll(0.0) is None and device.quit_requested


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
        drive=lambda inputs: calls["chassis"].append(np.array([inputs.base_motion.x, inputs.base_motion.rz])),
    )
    return controller, calls


def held_base_input(demo):
    """What the device sends the base while a layout is unconfirmed, with every stick pushed over."""
    demo.tablet.confirms = False
    demo.tablet.axes.update({i: 1.0 for i in range(1, 9)})
    demo.enter("TreadyTeleopState")
    return demo.poll()[0]


def test_base_held_input_commands_no_motion(demo):
    from kits.tready.treaded_base_core import TreadyTeleopState

    controller, calls = fake_base_controller()
    teleop = TreadyTeleopState(controller)
    teleop.receive_inputs(0.0, held_base_input(demo))
    assert teleop.update(0.0) is None, "no state change"
    assert not np.any(calls["flippers"][-1]) and not np.any(calls["chassis"][-1])


def test_a_hold_in_torque_mode_ends_with_the_layout_sent_again(demo):
    """While a layout is unconfirmed the parser misses Torque being turned off, leaving the sliders free: the held
    input leaves torque mode, which re-enters Teleop and so sends the layout again."""
    from kits.tready.treaded_base_core import TreadyCompliantFlippersState, TreadyTeleopState

    controller, _calls = fake_base_controller()
    held = held_base_input(demo)
    demo.tablet.confirms = True
    demo.poll(dt=1.0)
    compliant = TreadyCompliantFlippersState(controller)
    compliant.receive_inputs(0.0, held)
    assert isinstance(compliant.update(0.0), TreadyTeleopState)
    demo.tablet.sent.clear()
    demo.device.base_transition_handler(SimpleNamespace(), TreadyTeleopState(controller))
    demo.poll()
    assert demo.tablet.layouts() == ["drive.json"]


@pytest.mark.parametrize("path", sorted((CONFIG_DIR / "layouts").glob("*.json")), ids=lambda p: p.stem)
def test_every_layout_has_quit(path):
    """The demos give the device button 8 as Quit."""
    widgets = json.loads(path.read_text(encoding="utf-8"))
    assert any(w["type"] == "button" and w["channels"] == ["b8"] for w in widgets)


def test_a_drive_only_demo_gets_the_hold_without_writing_any(monkeypatch, tmp_path):
    from kits.tready import tready_mobile_io as mm
    from kits.tready.treaded_base_core import TreadyTeleopState

    tablet, parsed = FakeTablet(), []
    layout = copy_layout(tmp_path, "drive.json", "TreadwardDriveController.json")
    device = mm.TreadyMobileIO(
        tablet.m,
        {TreadyTeleopState: LayoutConfig(layout, lambda m: parsed.append(1) or ("parsed",))},
        quit_button=8,
    )
    device.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    tablet.confirms = False
    # Before any layout is confirmed there is nothing to send: base inputs would end its startup state
    assert device.poll(0.0) is None
    tablet.confirms = True
    device._retry_at = 0.0
    tablet.axes[2] = float("nan")
    (held,) = device.poll(0.0)
    assert held.base_motion.x == 0 and parsed == []
    tablet.buttons[8] = 1
    assert device.poll(0.0) is None and device.quit_requested
    tablet.buttons[8], tablet.axes[2] = 0, 0.0
    assert device.poll(0.0) == ("parsed",)


def test_drive_inputs_read_every_drive_layouts_base_controls(fake_mobile_io):
    from kits.tready.tready_mobile_io import drive_inputs

    m = fake_mobile_io
    m.axes.update({1: -0.25, 2: 0.5, 3: 0.1, 4: 0.2, 5: 0.3, 6: 0.4})
    driving = drive_inputs(m)
    assert (driving.base_motion.x, driving.base_motion.rz) == (0.5, -0.25)
    assert driving.flippers == [0.1, 0.2, 0.3, 0.4]
    m.press(b5=1)
    assert drive_inputs(m).flippers == [-0.5] * 4, "height up moves all four flippers"

    m.press(b3=1)
    assert drive_inputs(m).rear_up, "b3 rears up on the standard layout"
    assert not drive_inputs(m, actions={}).rear_up, "a layout without the actions drives instead"
    assert drive_inputs(m, actions={3: "deploy"}).deploy
    m.press(b1=1)
    assert drive_inputs(m).home, "reset comes before the layout's own buttons"
    m.press(b1=0, b6=1)
    assert drive_inputs(m).align_flippers


def test_with_payloads_calls_parsers_and_returns_fixed_values_as_they_are(fake_mobile_io):
    from kits.tready.tready_mobile_io import startup_inputs, with_payloads

    idle = object()
    parse = with_payloads(startup_inputs, idle, lambda m: m.get_button_state(2))
    fake_mobile_io.press(b1=1, b2=1)
    base, fixed, parsed = parse(fake_mobile_io)
    assert base.override_startup and fixed is idle and parsed == 1


def test_sampler_deploy_goes_to_the_base_and_the_payload(fake_mobile_io):
    from kits.tready.treadward_sampler_control import parse_drive, parse_startup

    base, payload = parse_drive(fake_mobile_io)
    assert not base.deploy and not payload.deploy
    fake_mobile_io.press(b3=1)
    base, payload = parse_drive(fake_mobile_io)
    assert base.deploy and payload.deploy
    fake_mobile_io.press(b3=0, b2=1)
    first, second = parse_startup(fake_mobile_io), parse_startup(fake_mobile_io)
    assert first[1].override_startup and first[1] is not second[1], "a fresh payload input each sample, for couple()"


def test_sampler_demo_loads_its_fixed_configs():
    from kits.tready.demo_runner import load_config
    from kits.tready.treadward_sampler_control import BASE_CONFIG, PAYLOAD_CONFIG

    base, payload = load_config(BASE_CONFIG), load_config(PAYLOAD_CONFIG)
    assert base.user_data["max_base_speed"] > 0, "the base config a TreadedBaseController needs"
    assert payload.names and "default" in payload.gains, "the payload's modules and gains"
