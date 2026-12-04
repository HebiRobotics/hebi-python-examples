"""Treaded base controller (kits/tready/treaded_base_core.py) against an imitated Tready, plus Mobile IO parsing."""

import json
import time
from types import SimpleNamespace

import numpy as np
import pytest

from conftest import REPO_ROOT, unique_family

TREADY_NAMES = [f"T{n + 1}_J2_track" for n in range(4)] + [f"T{n + 1}_J1_flipper" for n in range(4)]
CONFIG_DIR = REPO_ROOT / "kits" / "tready" / "config"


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


# ---------------------------------------------------------------- joystick-arm demo: layouts, dropouts, LED


def disconnected_state():
    from kits.tready.treaded_base_core import TreadyDisconnectedState

    return TreadyDisconnectedState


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
        tablet = self

        class Group:
            def send_command(self, cmd, *args):
                tablet.sent.append(("cmd", None))
                return True

            def send_command_with_acknowledgement(self, cmd, *args):
                return self.send_command(cmd)

            def send_layout(self, layout_file=None, layout=None, timeout_ms=None):
                display = next(w for w in layout if w["type"] == "text display")
                tablet.sent.append(("layout", display["id"]))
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


def test_unconfirmed_layout_holds_and_is_retried(demo):
    """The parser switched even if the tablet never got the layout, so the Rotate stick could drive the base."""
    demo.poll()
    demo.tablet.press(b3=1)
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


def test_gripper_button_is_momentary():
    """A toggle would be reset, and read as a tap, whenever the layout is sent again."""
    layout = json.loads((CONFIG_DIR / "layouts" / "TreadwardJoystickArmControlsGripperController.json").read_text(encoding="utf-8"))
    assert next(w for w in layout if w["id"] == "b4")["parameters"]["mode"] == "momentary"


@pytest.mark.parametrize("path", sorted((CONFIG_DIR / "layouts").glob("*.json")), ids=lambda p: p.stem)
def test_every_layout_has_quit(path):
    """The Tready demos give the updater button 8 as Quit, so each of their layouts must have it there."""
    widgets = json.loads(path.read_text(encoding="utf-8"))
    assert any(w["type"] == "button" and w["channels"] == ["b8"] for w in widgets)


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


def fake_ar_arm(targets, goals):
    """Enough of a hebi arm for ArmMobileIOControl: records the IK targets and goals it is asked for."""
    return SimpleNamespace(
        size=6,
        update=lambda: True,
        ik_target_xyz_so3=lambda seed, xyz, rot: targets.append(np.array(xyz)) or np.zeros(6),
        set_goal=goals.append,
        last_feedback=SimpleNamespace(position_command=np.zeros(6), position=np.zeros(6)),
        pending_command=SimpleNamespace(led=SimpleNamespace(color=None)),
    )


def fake_gripper(state):
    gripper = SimpleNamespace(state=state)
    gripper.close = lambda: setattr(gripper, "state", 1.0)
    gripper.open = lambda: setattr(gripper, "state", 0.0)
    gripper.toggle = lambda: setattr(gripper, "state", 1.0 - gripper.state)
    return gripper


def test_ar_arm_held_input_does_not_move_an_arm_that_is_tracking():
    """The AR demo's idle input didn't lock the arm: in teleop it tracked the placeholder phone pose. It was sent
    whenever a layout was unconfirmed."""
    from kits.arms.ar_control_sm import ArmControlState, ArmMobileIOControl, ArmMobileIOInputs

    targets, goals = [], []
    gripper = fake_gripper(1.0)
    ctrl = ArmMobileIOControl(fake_ar_arm(targets, goals), gripper)
    ctrl.state = ArmControlState.TELEOP
    ctrl.phone_xyz_home, ctrl.phone_rot_home = np.array([0.8, 0.4, 1.2]), np.eye(3)
    ctrl.last_locked_xyz, ctrl.last_locked_rot = np.array([0.5, 0.0, 0.0]), np.eye(3)
    ctrl.last_locked_seed = np.zeros(6)
    targets.clear()
    goals.clear()
    for _ in range(3):
        ctrl.update(ctrl.last_cmd_t + 0.01, ArmMobileIOInputs.idle())
    assert ctrl.state is ArmControlState.IDLE
    assert targets == [], "no new target was computed"
    assert len(goals) == 1, "just the goal that holds where it is"
    assert gripper.state == 1.0, "the gripper is left alone"


@pytest.mark.parametrize("use_gripper", [True, False])
def test_joystick_arm_held_input_keeps_the_arm_where_it_is(use_gripper):
    from kits.arms.joystick_control_sm import ArmControlState, ArmJoystickControl, ArmJoystickInputs

    targets, goals = [], []
    arm = fake_ar_arm(targets, goals)

    def fk(position, xyz_out, orientation_out):
        xyz_out[:] = [0.5, 0.0, 0.2]
        orientation_out[:] = np.eye(3)

    arm.FK, arm.end_effector = fk, fake_gripper(1.0)
    ctrl = ArmJoystickControl(arm, np.zeros(6), use_gripper=use_gripper)
    ctrl.state = ArmControlState.TELEOP
    ctrl.update(ctrl.last_cmd_t + 0.01, ArmJoystickInputs.idle())
    assert ctrl.state is ArmControlState.TELEOP
    assert [t.tolist() for t in targets] == [[0.5, 0.0, 0.2]], "the target is where the arm already is"
    assert arm.end_effector.state == 1.0

    def send(**kwargs):
        ctrl.update(ctrl.last_cmd_t + 0.01, ArmJoystickInputs(False, [0, 0, 0], [0, 0, 0], **kwargs))
        return arm.end_effector.state

    assert send(gripper_toggle=True) == (0.0 if use_gripper else 1.0)
    assert send() == (0.0 if use_gripper else 1.0)
    # The standalone demo still sends the state it wants
    assert send(gripper_closed=True) == 1.0
    assert send(gripper_closed=False) == (0.0 if use_gripper else 1.0)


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


def test_mast_held_input_stops_the_mast_and_leaves_the_light_on():
    from contextlib import nullcontext

    from kits.camera.pan_tilt_mast import CameraMastTeleopState, MastInputs

    velocities, transitions = [], []
    camera = SimpleNamespace(lock=nullcontext())
    controller = SimpleNamespace(
        camera=camera,
        mast=SimpleNamespace(set_velocity=lambda t, v: velocities.append(v)),
        transition_to=transitions.append,
    )
    CameraMastTeleopState(controller).receive_inputs(0.0, MastInputs.idle())
    assert velocities == [[0.0, 0.0]] and transitions == []
    assert camera.light_enable and camera.light_pwm == 0.4 and camera.zoom_level == 1.0
