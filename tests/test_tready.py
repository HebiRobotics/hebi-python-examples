"""Threaded treaded base (kits/tready/treaded_base*.py) against an imitated Tready, with the real MobileIOUpdater."""

import json
import time
from types import SimpleNamespace

import hebi
import numpy as np
import pytest
from conftest import REPO_ROOT, unique_family

CONFIG_DIR = REPO_ROOT / "kits" / "tready" / "config"


@pytest.fixture
def tready(imitation, fake_mobile_io, monkeypatch):
    """A TreadedBaseController wired to a MobileIOUpdater, not started. Yields (controller, updater, fake mobile io)."""
    from kits.tready import treaded_base as tb
    from kits.tready.mobile_io_manager import MobileIOUpdater, update_drive_mode, update_startup_mode
    from kits.tready.treaded_base_core import TreadedBase, TreadedBaseController, TreadyEStopState, TreadyExitState

    cfg = hebi.config.load_config(str(CONFIG_DIR / "tready.cfg.yaml"))
    family = unique_family("tready")
    cfg.families = [family]
    imitation([(family, name) for name in cfg.names])

    # Imitated modules report the M-stop as pressed; drive it from the test instead.
    monkeypatch.setattr(TreadedBase, "m_stopped", property(lambda self: getattr(self, "test_mstop", False)))
    base = TreadedBase.from_config(cfg)
    ctrl = TreadedBaseController(base, tb.TreadyInitialState, TreadyEStopState, TreadyExitState, max_base_speed=0.25)

    updater = MobileIOUpdater(
        fake_mobile_io,
        {
            tb.TreadyStartupState: (CONFIG_DIR / "layouts" / "TreadwardStartupController.json", update_startup_mode),
            tb.TreadyTeleopState: (CONFIG_DIR / "layouts" / "TreadwardDriveController.json", update_drive_mode),
        },
        quit_button=8,
    )
    ctrl._transition_handlers.append(updater.base_transition_handler)
    ctrl._update_handlers.append(updater.update_voltage_reading)
    ctrl._update_handlers.append(updater.update_torque_mode)
    ctrl._update_handlers.append(updater.update_startup_msg_base)
    yield ctrl, updater, fake_mobile_io
    if base.running:
        base.stop()


def pump(ctrl, updater, m, seconds, feed=True):
    """Main-loop stand-in: poll the updater and forward base inputs (feed=False simulates a Mobile IO dropout)."""
    deadline = time.time() + seconds
    while time.time() < deadline:
        if feed:
            inputs = updater.parse_mobile_io_feedback(m)
            if inputs is not None:
                ctrl.receive_inputs(inputs[0])
        time.sleep(0.02)


def wait_for(ctrl, updater, m, cls, timeout=5.0, feed=True):
    deadline = time.time() + timeout
    while time.time() < deadline and not isinstance(ctrl.state, cls):
        pump(ctrl, updater, m, 0.05, feed)
    return isinstance(ctrl.state, cls)


def test_startup_layout_is_sent(tready):
    """B1: the base thread started in the constructor, before handlers were registered, so the
    Initial -> Startup transition was missed and the startup layout never sent (demo stuck)."""
    from kits.tready import treaded_base as tb

    ctrl, updater, m = tready
    assert not ctrl.base.running, "constructor must not start the control thread"
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState), ctrl.state
    assert any(name == "send_layout" for name, _ in m.calls), "startup layout never sent"


def test_mobile_io_only_used_from_main_thread(tready):
    """B3: handlers on the base thread called the Mobile IO directly (including a blocking send_layout)."""
    from kits.tready import treaded_base as tb

    ctrl, updater, m = tready
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState)
    pump(ctrl, updater, m, 0.3)
    assert m.calls, "test precondition: the updater used the Mobile IO"
    assert set(m.call_threads) == {"MainThread"}, set(m.call_threads)


def test_reconnect_does_not_restart_homing(tready, monkeypatch):
    """B5: reconnecting re-ran the interrupted state's on_enter, restarting the homing move."""
    from kits.common.state_machine import DisconnectedState as TreadyDisconnectedState
    from kits.tready import treaded_base as tb

    ctrl, updater, m = tready
    homes = []
    original_home = ctrl.base.home
    monkeypatch.setattr(ctrl.base, "home", lambda *a, **k: (homes.append(1), original_home(*a, **k)))
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState)

    m.press(b1=1)  # home
    assert wait_for(ctrl, updater, m, tb.TreadyHomingState, timeout=2)
    m.press(b1=0)
    assert wait_for(ctrl, updater, m, TreadyDisconnectedState, timeout=3, feed=False)
    pump(ctrl, updater, m, 0.3)
    assert not isinstance(ctrl.state, TreadyDisconnectedState)
    assert len(homes) == 1, f"homing started {len(homes)} times"


def test_estop_drops_targets(tready):
    """B6: E-stop held the flipper position from when it was pressed; modules drive back to it on release."""
    from kits.tready import treaded_base as tb
    from kits.tready.treaded_base_core import TreadyEStopState

    ctrl, updater, m = tready
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState)
    ctrl.base.test_mstop = True
    assert wait_for(ctrl, updater, m, TreadyEStopState, timeout=2)
    assert ctrl.base.flipper_traj is None and ctrl.base.chassis_traj is None


def test_disconnect_stops_the_base(tready):
    """A9: with no Mobile IO input the last wheel velocity kept being sent, so the base kept driving."""
    from kits.tready import treaded_base as tb
    from kits.common.state_machine import DisconnectedState as TreadyDisconnectedState

    ctrl, updater, m = tready
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState)
    m.axes[2] = 1.0  # drive forward (left pad up/down)
    pump(ctrl, updater, m, 1.0)
    with ctrl.base.lock:
        assert np.any(np.abs(ctrl.base.wheel_cmd.velocity) > 0.1), "test precondition: base is driving"

    assert wait_for(ctrl, updater, m, TreadyDisconnectedState, timeout=3, feed=False)
    pump(ctrl, updater, m, 0.5, feed=False)
    with ctrl.base.lock:
        assert np.allclose(ctrl.base.wheel_cmd.velocity, 0.0)
        assert np.allclose(ctrl.base.flipper_cmd.velocity, 0.0)


def test_estop_released_resumes_teleop(tready):
    """Releasing the M-stop returns to the state the E-stop interrupted, without any Mobile IO reconnect."""
    from kits.tready import treaded_base as tb
    from kits.tready.treaded_base_core import TreadyEStopState

    ctrl, updater, m = tready
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState)
    ctrl.base.test_mstop = True
    assert wait_for(ctrl, updater, m, TreadyEStopState, timeout=2)

    ctrl.base.test_mstop = False
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState, timeout=2), ctrl.state


def test_mstop_during_disconnect_recovers(tready):
    """A10: ESTOP and DISCONNECTED handed control back and forth forever, never returning to the interrupted state."""
    from kits.tready import treaded_base as tb
    from kits.common.state_machine import DisconnectedState as TreadyDisconnectedState
    from kits.tready.treaded_base_core import TreadyEStopState

    ctrl, updater, m = tready
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState)
    assert wait_for(ctrl, updater, m, TreadyDisconnectedState, timeout=3, feed=False)

    ctrl.base.test_mstop = True
    assert wait_for(ctrl, updater, m, TreadyEStopState, timeout=2, feed=False)

    ctrl.base.test_mstop = False
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState, timeout=3), ctrl.state


def test_compliant_mode_labels_are_sent(tready):
    """B7: compliant mode's update handler read torque_labels_changed before any input set it (fault), and
    two inputs between control ticks could hide a label change."""
    from kits.tready import treaded_base as tb

    ctrl, updater, m = tready
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState)
    m.press(b2=1)  # torque mode
    assert wait_for(ctrl, updater, m, tb.TreadyCompliantFlippersState, timeout=2), ctrl.state
    pump(ctrl, updater, m, 0.3)
    assert isinstance(ctrl.state, tb.TreadyCompliantFlippersState), "compliant state faulted"
    assert any(name == "set_axis_label" and "Max" in str(args) for name, args in m.calls)


def test_stow_stops_driving(tready):
    """B10: Deployed applied the stow sample's joystick velocity, and Stowing never updates the chassis."""
    from kits.tready import treaded_base as tb
    from kits.tready.treaded_base_core import ChassisVelocity, TreadyInputs

    ctrl, updater, m = tready
    ctrl.start()
    assert wait_for(ctrl, updater, m, tb.TreadyTeleopState)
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
    [(0.0, "Battery: 0.00V"), (33.5, "Battery: 33.50V"), (31.5, "Low Battery: 31.50V"), (30.5, "CHARGE NOW! 30.50V")],
)
def test_mobile_io_shows_low_battery(fake_mobile_io, voltage, expected):
    """0 V is "no reading yet", not a dead battery."""
    from kits.tready.mobile_io_manager import MobileIOUpdater

    updater = MobileIOUpdater(fake_mobile_io, {}, quit_button=8)
    updater.voltage = voltage
    updater.flush()
    texts = [args[0] for name, args in fake_mobile_io.calls if name == "add_text"]
    assert texts and texts[-1].startswith(expected)


# ---------------------------------------------------------------- joystick-arm demo: layouts, dropouts, LED


def disconnected_state():
    from kits.common.state_machine import DisconnectedState

    return DisconnectedState


def poll_updater(updater, m):
    return updater.parse_mobile_io_feedback(m)


class FakeTablet:
    """A tablet behind hebi's real MobileIO class: records what is sent, and can refuse layouts or stop responding."""

    def __init__(self):
        import hebi
        from hebi._internal.mobile_io import MobileIO

        self.sent = []  # ("layout", name), ("led", color), or ("cmd", None)
        self.confirms, self.online = True, True
        self.axes, self.buttons, self.prev = {}, {}, {}
        self.rings = []  # (button, value) for each ring the tablet was told to set
        self.acks_rings = True
        self.texts = []  # the text display's contents in each layout sent
        self.colors = []  # the LED widgets' colors in each layout sent
        tablet = self

        class Group:
            def send_command(self, cmd, *args):
                tablet.sent.append(("cmd", None))
                return True

            def send_command_with_acknowledgement(self, cmd, *args):
                self.send_command(cmd)
                rings = [(i, int(cmd.io.e.get_int(i)[0])) for i in range(1, 9) if cmd.io.e.has_int(i)[0]]
                tablet.rings.extend(rings)
                return tablet.acks_rings or not rings

            def send_layout(self, layout_file=None, layout=None, timeout_ms=None):
                display = next(w for w in layout if w["type"] == "text display")
                tablet.sent.append(("layout", display["id"]))
                tablet.texts.append(display["parameters"]["text"][0])
                tablet.colors.append([w["parameters"]["color"] for w in layout if w["type"] == "led"])
                return tablet.confirms

        class RecordingMobileIO(MobileIO):
            def update(self, timeout_ms=None):
                return tablet.online

            def get_axis_state(self, i):
                return tablet.axes.get(i, 0.0)

            def get_button_state(self, i):
                return bool(tablet.buttons.get(i, 0))

            def get_button_diff(self, i):
                return tablet.buttons.get(i, 0) - tablet.prev.get(i, 0)

            def set_led_color(self, color, blocking=True):
                tablet.sent.append(("led", color))
                return super().set_led_color(color, blocking)

        self.m = object.__new__(RecordingMobileIO)
        self.m._group, self.m._cmd = Group(), hebi.GroupCommand(1)

    def press(self, **buttons):
        self.prev = dict(self.buttons)
        self.buttons.update({int(k[1:]): v for k, v in buttons.items()})

    def layouts(self):
        return [v for kind, v in self.sent if kind == "layout"]


def copy_layout(directory, name, source):
    """A copy of a real layout whose text display is renamed ``name``, so tests can tell the layouts apart."""
    widgets = json.loads((CONFIG_DIR / "layouts" / source).read_text(encoding="utf-8"))
    next(w for w in widgets if w["type"] == "text display")["id"] = name
    path = directory / name
    path.write_text(json.dumps(widgets), encoding="utf-8")
    return path


class ArmDemo:
    """The demo's updater and layout configs, stepped one poll at a time on a fake clock."""

    def __init__(self, monkeypatch, directory, use_gripper=False):
        from kits.tready import mobile_io_manager as mm
        from kits.tready.treaded_base import TreadyTeleopState
        from kits.arms.joystick_control_sm import ArmJoystickInputs
        from kits.tready.treaded_base_arm_joystick_control import make_teleop_layout_configs

        self.now = 1000.0
        monkeypatch.setattr(mm, "monotonic", lambda: self.now)
        self.tablet = FakeTablet()
        self.ARM = mm.MobileIOModes.ARM
        self.gripper = fake_gripper(0.0)  # stands in for the arm controller's, which applies each toggle
        self.updater = mm.MobileIOUpdater(
            self.tablet.m,
            make_teleop_layout_configs(
                copy_layout(directory, "drive.json", "TreadwardJoystickArmController.json"),
                copy_layout(directory, "arm.json", f"TreadwardJoystickArmControls{'Gripper' if use_gripper else ''}Controller.json"),
                (lambda: {4: self.gripper.state == 1.0}) if use_gripper else None,
            ),
            quit_button=8,
            other_idle_inputs=(ArmJoystickInputs.idle(),),
            alternates={TreadyTeleopState: (self.ARM,)},
        )
        self.enter("TreadyTeleopState")
        self.poll()
        assert self.showing == "drive.json"

    def enter(self, state):
        from kits.tready import treaded_base

        cls = disconnected_state() if state == "Disconnected" else getattr(treaded_base, state)
        self.updater.base_transition_handler(SimpleNamespace(), object.__new__(cls))

    def poll(self, dt=0.01):
        self.now += dt
        result = poll_updater(self.updater, self.tablet.m)
        if result is not None and result[1].gripper_toggle:
            self.gripper.toggle()
        self.tablet.prev = dict(self.tablet.buttons)
        return result

    def tap_switch(self):
        """Press and release the Arm / Drive button, then give the new layout a poll to be sent."""
        self.tablet.press(b3=1)
        self.poll()
        self.tablet.press(b3=0)
        self.poll()
        return self.poll()

    def to_arm(self):
        self.tap_switch()
        assert self.showing == "arm.json"
        self.tablet.sent.clear()

    @property
    def showing(self):
        return self.updater.layout_configs[self.updater.active_key].layout_path.name


def fake_gripper(state):
    gripper = SimpleNamespace(state=state)
    gripper.toggle = lambda: setattr(gripper, "state", 1.0 - gripper.state)
    gripper.open = lambda: setattr(gripper, "state", 0.0)
    return gripper


def assert_no_motion(inputs):
    base, arm = inputs
    assert base.flippers == [0.0] * 4 and base.base_motion.x == 0 and base.base_motion.rz == 0
    assert not (base.home or base.align_flippers or base.torque_mode or arm.home)
    assert not arm.gripper_toggle and arm.gripper_closed is None, "the gripper is left alone"
    assert not np.any(arm.delta_xyz) and not np.any(arm.delta_rot_xyz)


def moves(inputs):
    base, arm = inputs
    return bool(base.base_motion.x or base.base_motion.rz or np.any(arm.delta_rot_xyz))


@pytest.fixture
def demo(monkeypatch, tmp_path):
    return ArmDemo(monkeypatch, tmp_path)


@pytest.fixture
def gripper_demo(monkeypatch, tmp_path):
    return ArmDemo(monkeypatch, tmp_path, use_gripper=True)


def test_joystick_arm_torque_button_reaches_base_inputs(demo):
    """The Torque button (b2) was never read by the joystick-arm demo, so torque mode could not be entered."""
    demo.poll()
    demo.tablet.press(b2=1)
    base, arm = demo.poll()
    assert base.torque_mode and base.torque_toggle
    # Torque mode puts roll/pitch/etc on sliders 3-6: they must not drive the arm
    demo.tablet.axes.update({3: 1.0, 4: 1.0, 5: 1.0, 6: 1.0})
    _, arm = demo.poll()
    assert not np.any(arm.delta_xyz) and not np.any(arm.delta_rot_xyz)


def test_joystick_arm_drive_layout_has_no_arm_controls(demo):
    demo.poll()
    demo.tablet.axes.update({1: 0.3, 2: 0.4, 3: 0.5, 4: -0.25, 5: 0.1, 6: 0.2, 7: 1.0, 8: 1.0})
    base, arm = demo.poll()
    assert base.flippers == [0.5, -0.25, 0.1, 0.2] and base.base_motion.x == 0.4
    assert not np.any(arm.delta_xyz) and not np.any(arm.delta_rot_xyz)
    demo.tablet.press(b1=1)
    base, arm = demo.poll()
    assert base.home and not arm.home


def test_joystick_arm_layout_controls_only_the_arm(demo):
    from kits.tready.treaded_base_arm_joystick_control import ARM_ROTATE_SCALE, ARM_WRIST_SCALE, ARM_XYZ_SCALE

    demo.to_arm()
    demo.tablet.axes.update({1: 0.3, 2: 0.4, 3: -1.0, 4: 1.0, 7: 0.5, 8: -0.5})
    base, arm = demo.poll()
    assert base.flippers == [0.0] * 4 and base.base_motion.x == 0 and base.base_motion.rz == 0
    assert list(arm.delta_xyz) == pytest.approx([-0.5 * ARM_XYZ_SCALE, -0.5 * ARM_XYZ_SCALE, ARM_XYZ_SCALE])
    assert list(arm.delta_rot_xyz) == pytest.approx([0.4 * ARM_ROTATE_SCALE, -0.3 * ARM_ROTATE_SCALE, -ARM_WRIST_SCALE])
    demo.tablet.press(b1=1)
    base, arm = demo.poll()
    assert arm.home and not base.home
    demo.tablet.press(b1=0, b8=1)
    assert demo.poll()[0].quit


def test_joystick_arm_layout_unavailable_in_torque_mode(demo):
    demo.poll()
    demo.tablet.press(b2=1, b3=1)
    base, _ = demo.poll()
    demo.tablet.press(b3=0)
    demo.poll()
    demo.poll()
    assert base.torque_mode and demo.showing == "drive.json"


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


def test_hold_rules_come_from_the_layout():
    from kits.tready.mobile_io_manager import is_released

    widgets = [
        {"type": "button", "channels": ["b2"], "parameters": {}},
        {"type": "joystick", "channels": ["a1", "a2"], "parameters": {}},
        {"type": "slider", "channels": ["a3"], "parameters": {"snap": 0}},
        {"type": "slider", "channels": ["a4"], "parameters": {}},  # stays where it is put: may be off center
        {"type": "text display", "channels": ["text1"], "parameters": {}},
    ]

    def released(axes=(), buttons=()):
        axes, buttons = dict(axes), dict(buttons)
        m = SimpleNamespace(get_axis_state=lambda i: axes.get(i, 0.0), get_button_state=lambda i: buttons.get(i, 0))
        return is_released(m, widgets)

    assert released(axes={4: 1.0, 7: 1.0}, buttons={5: 1}), "controls that don't snap or aren't on the layout don't count"
    assert not any(released(axes={i: 0.5}) for i in (1, 2, 3))
    assert not released(axes={2: float("nan")})
    assert not released(buttons={2: 1})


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
@pytest.mark.parametrize("controllers_tripped", [True, False])
def test_held_stick_does_nothing_after_a_dropout(demo, layout, controllers_tripped):
    demo.poll()
    if layout == "arm.json":
        demo.to_arm()
    demo.tablet.axes[2] = 1.0  # Drive on one layout, Rotate on the other
    assert moves(demo.poll())
    demo.tablet.online = False
    demo.poll()
    demo.poll(dt=1.5)
    if controllers_tripped:
        demo.enter("Disconnected")
    demo.tablet.online = True
    assert_no_motion(demo.poll())
    if controllers_tripped:
        demo.enter("TreadyTeleopState")
    for _ in range(5):
        assert_no_motion(demo.poll(dt=0.3))
    assert "Center the sticks" in demo.updater._sent_status[0]
    demo.tablet.axes[2] = 0.0
    demo.poll()
    demo.tablet.axes[2] = 1.0
    assert moves(demo.poll()) and demo.showing == layout


@pytest.mark.parametrize("button", ["b1", "b2", "b5", "b6", "b7"])
def test_button_still_held_when_a_layout_arrives_does_nothing(demo, button):
    """Override on the startup layout is Home on this one: a finger still on it started a homing move."""
    demo.enter("TreadyTeleopState")
    demo.tablet.press(**{button: 1})
    for _ in range(3):
        assert_no_motion(demo.poll())
    demo.tablet.press(**{button: 0})
    demo.poll()
    demo.tablet.press(b1=1)
    assert demo.poll()[0].home


def test_short_gap_in_samples_does_not_hold(demo):
    demo.poll()
    demo.tablet.axes[2] = 1.0
    demo.poll()
    demo.tablet.online = False
    demo.poll()
    demo.tablet.online = True
    assert moves(demo.poll(dt=0.3))


def test_held_stick_does_nothing_after_switching_layouts(demo):
    demo.poll()
    demo.tablet.axes[2] = 1.0
    assert moves(demo.poll())
    demo.tablet.press(b3=1)
    demo.poll()
    demo.tablet.press(b3=0)
    assert_no_motion(demo.poll())
    assert_no_motion(demo.poll())
    demo.tablet.axes[2] = float("nan")  # not reported yet is not the same as centered
    assert_no_motion(demo.poll())
    demo.tablet.axes[2] = 1.0
    assert_no_motion(demo.poll())
    demo.tablet.axes[2] = 0.0
    demo.poll()
    demo.tablet.axes[2] = 1.0
    assert moves(demo.poll()) and demo.showing == "arm.json"


def test_gripper_toggles_once_per_press_and_only_from_a_press(gripper_demo):
    demo = gripper_demo
    demo.to_arm()
    demo.tablet.press(b4=1)
    assert demo.poll()[1].gripper_toggle and demo.gripper.state == 1.0
    demo.poll()  # still held down: not a new press
    demo.tablet.press(b4=0)
    demo.poll()
    assert demo.gripper.state == 1.0
    # Re-sent on reconnect and unconfirmed, then switching away and back: nothing sends a gripper command
    demo.tablet.confirms = False
    demo.enter("TreadyTeleopState")
    assert_no_motion(demo.poll())
    demo.tablet.confirms = True
    demo.poll(dt=1.0)
    inputs = demo.tap_switch()[1]
    assert demo.showing == "drive.json" and inputs.gripper_closed is None and not inputs.gripper_toggle
    demo.to_arm()
    demo.tablet.press(b4=1)
    demo.poll()
    assert demo.gripper.state == 0.0


def test_gripper_ring_shows_the_gripper_state(gripper_demo):
    demo = gripper_demo
    demo.to_arm()
    demo.poll()
    assert demo.tablet.rings == [(4, 0)]
    demo.tablet.rings.clear()
    demo.tablet.press(b4=1)
    demo.poll()
    demo.tablet.press(b4=0)
    demo.poll()
    demo.poll()
    assert demo.tablet.rings == [(4, 1)], "sent once per change"
    # A layout that is sent again has no lit rings
    demo.tablet.rings.clear()
    demo.enter("TreadyTeleopState")
    demo.poll()
    assert demo.tablet.rings == [(4, 1)]
    # The ring follows the gripper itself, whatever moved it
    demo.tablet.rings.clear()
    demo.gripper.open()
    demo.poll()
    demo.poll()
    assert demo.tablet.rings == [(4, 0)]
    # Not left in MobileIO's command: later sends, and other layouts, don't carry it
    demo.tablet.rings.clear()
    demo.updater.voltage = 33.0
    demo.poll()
    demo.tap_switch()
    demo.poll()
    assert demo.showing == "drive.json" and demo.tablet.rings == []


def test_unacknowledged_gripper_ring_is_retried(gripper_demo):
    demo = gripper_demo
    demo.tablet.acks_rings = False
    demo.to_arm()
    demo.tablet.rings.clear()
    for _ in range(10):
        demo.poll()
    assert len(demo.tablet.rings) <= 1, "retries are rate limited"
    demo.tablet.acks_rings = True
    demo.tablet.rings.clear()
    demo.poll(dt=demo.updater.LAYOUT_RETRY_S)
    demo.poll()
    assert demo.tablet.rings == [(4, 0)]


def test_joystick_arm_without_gripper_sends_no_ring(demo):
    demo.to_arm()
    demo.tablet.press(b4=1)
    demo.poll()
    demo.poll()
    assert demo.tablet.rings == []


@pytest.mark.parametrize(
    "layout_name, channel",
    [
        ("TreadwardJoystickArmController.json", "b3"),
        ("TreadwardJoystickArmControlsController.json", "b3"),
        ("TreadwardJoystickArmControlsGripperController.json", "b3"),
        ("TreadwardJoystickArmControlsGripperController.json", "b4"),
        ("TreadwardARArmController.json", "b4"),
    ],
)
def test_switch_and_gripper_buttons_are_momentary(layout_name, channel):
    """The switch buttons act on release, which a toggle can't signal, and each Gripper press must be an edge."""
    layout = json.loads((CONFIG_DIR / "layouts" / layout_name).read_text(encoding="utf-8"))
    assert next(w for w in layout if w["channels"] == [channel])["parameters"]["mode"] == "momentary"


def test_ar_gripper_toggles_per_press_and_a_new_layout_leaves_it(monkeypatch, tmp_path):
    """The AR layout's Gripper was a toggle: a layout sent again reset it, and the demo then opened the gripper."""
    from kits.arms.ar_control_sm import ArmMobileIOInputs
    from kits.arms.arm_controller import ArmController
    from kits.tready import mobile_io_manager as mm
    from kits.tready import treaded_base_arm_io_control as demo
    from kits.tready.treaded_base import TreadyTeleopState

    now = [1000.0]
    monkeypatch.setattr(mm, "monotonic", lambda: now[0])
    tablet = FakeTablet()
    # The fake tablet reports no phone pose
    monkeypatch.setattr(type(tablet.m), "position", property(lambda self: np.zeros(3)), raising=False)
    monkeypatch.setattr(demo, "phone_rotation", lambda m: np.eye(3))
    gripper = fake_gripper(0.0)
    gripper.close = lambda: setattr(gripper, "state", 1.0)
    ring = demo.BUTTONS["gripper"]
    updater = mm.MobileIOUpdater(
        tablet.m,
        {
            TreadyTeleopState: mm.LayoutConfig(
                copy_layout(tmp_path, "ar.json", "TreadwardARArmController.json"),
                demo.parse_drive_mode,
                button_outputs=lambda: {ring: gripper.state == 1.0},
            )
        },
        quit_button=demo.BUTTONS["quit"],
        other_idle_inputs=(ArmMobileIOInputs.idle(),),
    )
    controller = SimpleNamespace(gripper=gripper, prefix="")
    for name in ("set_gripper", "toggle_gripper", "apply_gripper"):
        setattr(controller, name, getattr(ArmController, name).__get__(controller))

    def poll(**buttons):
        tablet.press(**buttons)
        now[0] += 0.01
        result = poll_updater(updater, tablet.m)
        tablet.prev = dict(tablet.buttons)
        if result is not None:
            controller.apply_gripper(result[1])
        return result

    updater.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    poll()
    poll(b4=1)
    assert gripper.state == 1.0
    poll()  # still held: not a new press
    poll(b4=0)
    assert gripper.state == 1.0 and (ring, 1) in tablet.rings
    # A layout sent again resets every button: the gripper stays closed, and its ring is lit again
    tablet.rings.clear()
    updater.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    poll()
    poll()
    assert gripper.state == 1.0 and tablet.rings == [(ring, 1)]
    poll(b4=1)
    assert gripper.state == 0.0


@pytest.mark.parametrize("layout", ["drive.json", "arm.json"])
def test_layouts_switch_when_the_button_is_released(demo, layout):
    """A button still held when a different layout loads stays on, so nothing is sent until it is lifted."""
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


def test_held_inputs_read_the_demos_quit_button(tmp_path):
    """Quit isn't always button 8: while a layout is unconfirmed, the updater reads the one the demo gives it."""
    from kits.tready import mobile_io_manager as mm
    from kits.tready.treaded_base import TreadyTeleopState

    tablet = FakeTablet()
    layout = copy_layout(tmp_path, "drive.json", "TreadwardDriveController.json")
    updater = mm.MobileIOUpdater(tablet.m, {TreadyTeleopState: (layout, lambda m: ("parsed",))}, quit_button=5)
    updater.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    assert poll_updater(updater, tablet.m) == ("parsed",)
    tablet.confirms = False
    updater.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    tablet.buttons[8] = 1
    assert not poll_updater(updater, tablet.m)[0].quit
    tablet.buttons[5] = 1
    assert poll_updater(updater, tablet.m)[0].quit


def test_joystick_arm_speed_limits_are_slow():
    """A coworker reported a rapid rotation of the arm into a flipper from the rotate joystick."""
    from kits.tready.treaded_base_arm_joystick_control import ARM_ROTATE_SCALE, ARM_WRIST_SCALE, ARM_XYZ_SCALE

    assert ARM_XYZ_SCALE <= 0.1 and ARM_ROTATE_SCALE <= 0.25 and ARM_WRIST_SCALE <= 0.4


def test_arm_home_position_is_centred():
    """Arm CoM and end effector sit on the arm's centreline at about J1=0.14 rad (computed from the arm HRDF)."""
    import hebi

    cfg = hebi.config.load_config(str(CONFIG_DIR / "tready-arm-A-2240-06G.cfg.yaml"))
    assert abs(cfg.user_data["home_position"][0] - 0.14) < 0.03


# ---------------------------------------------------------------- held inputs: what each controller gets while holding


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
    """What the updater sends the base while a layout is unconfirmed, with every stick pushed over."""
    demo.tablet.confirms = False
    demo.tablet.axes.update({i: 1.0 for i in range(1, 9)})
    demo.enter("TreadyTeleopState")
    return demo.poll()[0]


def test_base_held_input_commands_no_motion(demo):
    from kits.tready.treaded_base import TreadyTeleopState

    controller, calls = fake_base_controller()
    teleop = TreadyTeleopState(controller)
    teleop.receive_inputs(0.0, held_base_input(demo))
    assert teleop.update() is None, "no state change"
    assert not np.any(calls["flippers"][-1]) and not np.any(calls["chassis"][-1])


def test_a_hold_in_torque_mode_ends_with_the_layout_sent_again(demo):
    """A short dropout may not trip the base's timeout. The parser then misses Torque being turned off, leaving the
    sliders free: the held input leaves torque mode, which re-enters Teleop and so sends the layout again."""
    from kits.tready.treaded_base import TreadyCompliantFlippersState, TreadyTeleopState

    controller, calls = fake_base_controller()
    held = held_base_input(demo)
    demo.tablet.confirms = True
    demo.poll(dt=1.0)
    compliant = TreadyCompliantFlippersState(controller)
    compliant.receive_inputs(0.0, held)
    assert isinstance(compliant.update(), TreadyTeleopState)
    demo.tablet.sent.clear()
    demo.updater.base_transition_handler(SimpleNamespace(), TreadyTeleopState(controller))
    demo.poll()
    assert demo.tablet.layouts() == ["drive.json"]


def test_mast_idle_input_stops_the_mast_and_leaves_the_light_on():
    from contextlib import nullcontext

    from kits.camera.pan_tilt_mast import CameraMastTeleopState, MastInputs

    from kits.camera.pan_tilt_mast import MastController

    velocities = []
    camera = SimpleNamespace(lock=nullcontext())
    controller = SimpleNamespace(camera=camera, mast=SimpleNamespace(set_velocity=lambda t, v: velocities.append(v)))
    controller.set_camera = MastController.set_camera.__get__(controller)
    teleop = CameraMastTeleopState(controller)
    teleop.receive_inputs(0.0, MastInputs.idle())
    assert velocities == [[0.0, 0.0]] and teleop.update(0.0) is None
    assert camera.light_enable and camera.light_pwm == 0.4 and camera.zoom_level == 1.0


@pytest.mark.parametrize("path", sorted((CONFIG_DIR / "layouts").glob("*.json")), ids=lambda p: p.stem)
def test_every_layout_can_be_released_and_has_quit(path):
    """A layout that never reads as released would lock its demo up. The demos also give the updater button 8 as Quit."""
    from kits.tready.mobile_io_manager import is_released

    widgets = json.loads(path.read_text(encoding="utf-8"))
    at_rest = SimpleNamespace(get_axis_state=lambda i: 0.0, get_button_state=lambda i: 0)
    assert is_released(at_rest, widgets)
    assert any(w["type"] == "button" and w["channels"] == ["b8"] for w in widgets)


def test_a_drive_only_demo_gets_the_hold_without_writing_any(monkeypatch, tmp_path):
    from kits.tready import mobile_io_manager as mm
    from kits.tready.treaded_base import TreadyTeleopState

    tablet, parsed = FakeTablet(), []
    layout = copy_layout(tmp_path, "drive.json", "TreadwardDriveController.json")
    updater = mm.MobileIOUpdater(tablet.m, {TreadyTeleopState: (layout, lambda m: parsed.append(1) or ("parsed",))}, quit_button=8)
    updater.base_transition_handler(SimpleNamespace(), object.__new__(TreadyTeleopState))
    tablet.confirms = False
    tablet.axes[2] = 1.0
    # Before any layout is confirmed there is nothing to send: base inputs would end its startup state
    assert poll_updater(updater, tablet.m) is None
    tablet.confirms = True
    updater._retry_at = 0.0
    (held,) = poll_updater(updater, tablet.m)
    assert held.base_motion.x == 0 and not held.quit and parsed == []
    tablet.buttons[8] = 1
    assert poll_updater(updater, tablet.m)[0].quit
    tablet.buttons[8], tablet.axes[2] = 0, 0.0
    assert poll_updater(updater, tablet.m) == ("parsed",)


def test_switching_still_works_while_holding(demo):
    demo.tablet.axes[2] = 1.0
    demo.enter("TreadyTeleopState")
    assert_no_motion(demo.poll())
    demo.tablet.press(b3=1)
    assert_no_motion(demo.poll())
    demo.tablet.press(b3=0)
    assert_no_motion(demo.poll())
    demo.poll()
    assert demo.showing == "arm.json"
