"""Arm controllers in kits/arms (and Rosie's arm setup), run against imitated arms."""

import time
from pathlib import Path
from types import SimpleNamespace

import hebi
import numpy as np
import pytest
from conftest import REPO_ROOT, unique_family

ARMS_CONFIG = REPO_ROOT / "kits" / "arms" / "config"
HOME = [0.0, 1.2, 1.8, 2.2, -1.57, 0.0]


def imitated_arm(imitation, lookup, cfg_path: Path, extra_names=(), tag="arm"):
    """Load an arm config, re-family it to a unique pytest family, imitate it, and create the arm."""
    cfg = hebi.config.load_config(str(cfg_path))
    family = unique_family(tag)
    imitation([(family, name) for name in [*cfg.names, *extra_names]])
    cfg.families = [family]
    return hebi.arm.create_from_config(cfg, lookup), cfg


def run_until(predicate, step, timeout_s=5.0):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        step(time.time())
        if predicate():
            return True
    return False


# The arm controllers run their own control thread (Controller.start()/stop()). Imitated modules report
# the M-stop as pressed, so tests drive it with this flag instead.
@pytest.fixture(autouse=True)
def no_mstop(monkeypatch):
    monkeypatch.setattr(hebi.arm.Arm, "m_stopped", property(lambda self: getattr(self, "test_mstop", False)))


def wait_for(ctrl, cls, timeout_s=5.0, feed=None):
    deadline = time.time() + timeout_s
    while time.time() < deadline and not isinstance(ctrl.state, cls):
        if feed is not None:
            ctrl.receive_inputs(feed())
        time.sleep(0.02)
    return isinstance(ctrl.state, cls)


@pytest.fixture
def started():
    """Stops every controller passed to it at the end of the test."""
    controllers = []

    def start(ctrl):
        controllers.append(ctrl)
        ctrl.start()
        return ctrl

    yield start
    for ctrl in controllers:
        if ctrl.running:
            ctrl.stop()


def fake_gripper(state):
    gripper = SimpleNamespace(state=state)
    gripper.close = lambda: setattr(gripper, "state", 1.0)
    gripper.open = lambda: setattr(gripper, "state", 0.0)
    return gripper


def fake_arm_controller(gripper):
    """Just enough of an ArmController for its states' receive_inputs: the real gripper methods, recorded moves."""
    from kits.arms.arm_controller import ArmController

    moves = []
    ctrl = SimpleNamespace(gripper=gripper, prefix="", goal_time=0.1, moves=moves, move_to=lambda target, duration: moves.append(target))
    for name in ("set_gripper", "toggle_gripper", "apply_gripper"):
        setattr(ctrl, name, getattr(ArmController, name).__get__(ctrl))
    return ctrl


class FakeOvertorqueMonitor:
    """Stands in for the arm's OvertorqueFaultMonitorPlugin; the test trips it by setting ``faulted``."""

    def __init__(self):
        self.faulted = False
        self.resets = 0

    def is_faulted(self):
        return self.faulted

    def faulted_joint_and_torque(self):
        return 1, 12.0

    def reset(self):
        self.faulted = False
        self.resets += 1


# ---------------------------------------------------------------- arm_controller


def ready_arm_controller(arm, **kwargs):
    """An ArmController with only the shared states, plus a ready state that holds and homes on the home input."""
    from kits.arms import arm_controller as ac
    from kits.common.state_machine import ControllerState

    class ReadyState(ControllerState):
        def on_enter(self, from_state, **kwargs):
            self.controller.hold_position()

        def receive_inputs(self, t_now, inputs, **kwargs):
            self.controller.apply_gripper(inputs)
            if inputs.home:
                self.request(ac.ArmHomingState(self.controller))

    return ac.ArmController(arm, ready_state=ReadyState, **kwargs)


def plain_inputs(home=False, clear_fault=False):
    """The inputs the shared arm states read, with the gripper left as it is."""
    from kits.arms.arm_controller import ArmInputs

    return ArmInputs(home=home, clear_fault=clear_fault)


def check_overtorque_holds_until_cleared(started, ctrl, *, idle, busy, clear, while_faulted=None):
    """The overtorque handling every arm with a ready state shares: yellow and holding until cleared, then ready.

    :param idle: Returns inputs that ask for nothing.
    :param busy: Returns inputs that would move the arm or change its state outside the fault.
    :param clear: Returns inputs that clear the fault (home or clear_fault).
    :param while_faulted: Called once the fault shows, for a demo's own checks.
    """
    from kits.arms.arm_controller import ArmOvertorqueState

    ctrl.overtorque_monitor = monitor = FakeOvertorqueMonitor()
    started(ctrl)

    assert wait_for(ctrl, ctrl.ready_state, feed=idle)
    monitor.faulted = True
    assert wait_for(ctrl, ArmOvertorqueState, feed=idle)
    with ctrl.arm.lock:
        color = ctrl.arm.pending_command[0].led.color
    assert (color.r, color.g, color.b) == (255, 255, 0), "yellow"
    if while_faulted is not None:
        while_faulted()
    for _ in range(10):
        ctrl.receive_inputs(busy())
        time.sleep(0.02)
    assert isinstance(ctrl.state, ArmOvertorqueState) and monitor.resets == 0
    # Cleared into the ready state (holding), not Homing
    assert wait_for(ctrl, ctrl.ready_state, feed=clear)
    assert monitor.resets == 1


def test_arm_controller_holds_on_startup_and_homes_on_input(imitation, lookup, started):
    """Startup goes straight to the ready state without moving; Homing returns there."""
    from kits.arms import arm_controller as ac

    arm, cfg = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml")
    ctrl = started(ready_arm_controller(arm, **{**ac.homing_config(cfg), "homing_time": 0.3}))
    assert wait_for(ctrl, ctrl.ready_state, feed=plain_inputs)
    assert wait_for(ctrl, ac.ArmHomingState, feed=lambda: plain_inputs(home=True))
    assert np.allclose(ctrl.arm_home, cfg.user_data["home_position"]) and ctrl.homing_time == 0.3
    assert wait_for(ctrl, ctrl.ready_state, feed=plain_inputs)


def test_arm_overtorque_holds_until_cleared(imitation, lookup, started):
    """An arm with a ready state handles the overtorque monitor: yellow and holding until clear_fault (or home)."""
    from kits.arms import arm_controller as ac

    arm, cfg = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml")
    ctrl = ready_arm_controller(arm, **ac.homing_config(cfg))
    check_overtorque_holds_until_cleared(started, ctrl, idle=plain_inputs, busy=plain_inputs, clear=lambda: plain_inputs(clear_fault=True))


def test_arm_without_a_ready_state_ignores_the_overtorque_monitor():
    from kits.arms.arm_controller import ArmController

    monitor = FakeOvertorqueMonitor()
    monitor.faulted = True
    ctrl = SimpleNamespace(ready_state=None, overtorque_monitor=monitor, state=None)
    assert ArmController.pre_update(ctrl, 0.0) is None
    ctrl.ready_state = object
    assert ArmController.pre_update(ctrl, 0.0) is not None


def test_home_button_reads_clear_fault_while_overtorqued():
    """The home button is relabelled only on entering and leaving the fault."""
    from kits.arms import arm_controller as ac
    from kits.common.state_machine import ReadyStartupState

    sent = []
    handlers = []
    device = SimpleNamespace(set_button_label=lambda button, label: sent.append((button, label)))
    ac.show_clear_fault(device, SimpleNamespace(add_transition_handler=handlers.append))
    on_transition = handlers[0]

    on_transition(None, ReadyStartupState(None))
    assert sent == []  # still the home label: nothing to send

    on_transition(None, ac.ArmOvertorqueState(None))
    assert sent == [(1, ac.CLEAR_FAULT_LABEL)]

    on_transition(None, ReadyStartupState(None))
    on_transition(None, ac.ArmHomingState(None))
    assert sent == [(1, ac.CLEAR_FAULT_LABEL), (1, ac.HOME_LABEL)]


def test_arm_led_colors_are_the_same_in_every_demo():
    """Homing is magenta, disconnected is blue, an overtorque fault is yellow, a state without a color is transparent."""
    from kits.arms.arm_controller import ArmController, ArmHomingState, ArmOvertorqueState
    from kits.common.state_machine import DisconnectedState, ReadyStartupState

    led = SimpleNamespace(color="")
    controller = SimpleNamespace(arm=SimpleNamespace(pending_command=SimpleNamespace(led=led)))

    for state_cls, color in [
        (ArmHomingState, "magenta"),
        (DisconnectedState, "blue"),
        (ArmOvertorqueState, "yellow"),
        (ReadyStartupState, "transparent"),
    ]:
        ArmController._set_led_color(controller, object.__new__(state_cls))
        assert led.color == color, state_cls.__name__


# ---------------------------------------------------------------- joystick_control_sm


def test_joystick_teleop_sets_goal(imitation, lookup):
    """A1: teleop goals are built with add_waypoint(position=...) and no `t`, which raises on hebi >= 2.16.1."""
    from kits.arms.joystick_control_sm import ArmControlState, ArmJoystickControl, ArmJoystickInputs

    arm, _ = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml")
    ctrl = ArmJoystickControl(arm, HOME, homing_time=0.3)
    idle = ArmJoystickInputs(False, [0, 0, 0], [0, 0, 0], False)

    def step(t):
        ctrl.update(t, idle)
        ctrl.send()

    assert run_until(lambda: ctrl.state is ArmControlState.TELEOP, step), ctrl.state
    ctrl.update(time.time(), ArmJoystickInputs(False, [0.02, 0, 0], [0, 0, 0], False))
    assert arm.trajectory is not None


def test_joystick_joint_target_is_a_copy(imitation, lookup):
    """A2: joint_target must not alias the feedback buffer (it's modified in place for the shoulder flip)."""
    from kits.arms.joystick_control_sm import ArmControlState, ArmJoystickControl, ArmJoystickInputs

    arm, _ = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml")
    arm.update()
    ctrl = ArmJoystickControl(arm, HOME, homing_time=0.3)
    assert not np.shares_memory(ctrl.joint_target, arm.last_feedback.position_command)
    assert not np.any(np.isnan(ctrl.joint_target))

    idle = ArmJoystickInputs(False, [0, 0, 0], [0, 0, 0], False)

    def step(t):
        ctrl.update(t, idle)
        ctrl.send()

    assert run_until(lambda: ctrl.state is ArmControlState.TELEOP, step)
    assert not np.shares_memory(ctrl.joint_target, arm.last_feedback.position_command)


# ---------------------------------------------------------------- ar_control_sm


def test_ar_teleop_home_button_homes(imitation, lookup, started):
    """The home button was ignored while tracking (Teleop)."""
    from kits.arms import pose_teleop as pt
    from kits.arms.arm_controller import ArmHomingState

    arm, cfg = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml")
    ctrl = started(pt.PoseTeleopController.from_config(arm, cfg, mapping=pt.device_frame_mapping))

    def inputs(**kw):
        return pt.PoseInputs(xyz=np.zeros(3), rot=np.eye(3), **kw)

    assert wait_for(ctrl, pt.PoseIdleState, feed=inputs)
    ctrl.receive_inputs(inputs())  # Idle starts tracking once it has seen active off
    # An input only records a request; the transition happens on the next control tick.
    assert wait_for(ctrl, pt.PoseTeleopState, feed=lambda: inputs(active=True))
    assert wait_for(ctrl, ArmHomingState, feed=lambda: inputs(active=True, home=True))


def test_ar_overtorque_holds_until_home(imitation, lookup, started):
    """Every pose teleop arm handles the overtorque monitor: yellow and holding until home (or clear_fault)."""
    from kits.arms import pose_teleop as pt

    def inputs(**kw):
        return pt.PoseInputs(xyz=np.zeros(3), rot=np.eye(3), **kw)

    arm, cfg = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml")
    check_overtorque_holds_until_cleared(
        started,
        pt.PoseTeleopController.from_config(arm, cfg, mapping=pt.device_frame_mapping),
        idle=inputs,
        busy=lambda: inputs(active=True),  # unlocked
        clear=lambda: inputs(home=True),
    )


def write_wtf(path: Path, positions, t=0.2):
    waypoints = ",\n".join(f'{{t: {t}, positions: [{", ".join(map(str, p))}], type: "Stop"}}' for p in positions)
    path.write_text(f'{{version: "0.0", num_joints: {len(positions[0])}, waypoints: [\n{waypoints}\n]}}')
    return path


def test_playback_file_loads_relative_to_the_arm_config(tmp_path):
    from kits.arms import pose_teleop as pt

    def cfg(**user_data):
        return SimpleNamespace(config_location=str(tmp_path), user_data=user_data)

    assert pt.load_playback_goal(cfg(), 6) is None, "no playback_file: no playback"
    write_wtf(tmp_path / "loop.wtf", [HOME, [0.5, *HOME[1:]]])
    goal = pt.load_playback_goal(cfg(playback_file="loop.wtf"), 6)
    assert goal.waypoint_count == 2 and np.allclose(pt._first_position(goal), HOME)
    with pytest.raises(ValueError, match="6 joints, the arm has 5"):
        pt.load_playback_goal(cfg(playback_file="loop.wtf"), 5)

    example = SimpleNamespace(config_location=str(ARMS_CONFIG), user_data={"playback_file": "A-2580-06G.playback_example.wtf"})
    assert np.allclose(pt._first_position(pt.load_playback_goal(example, 6)), HOME), "example starts at home"


def test_playback_loops_the_file_until_the_input_turns_off(imitation, lookup, started, tmp_path, monkeypatch):
    from kits.arms import pose_teleop as pt
    from kits.arms.arm_controller import ArmHomingState

    arm, cfg = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml")
    cfg.user_data["playback_file"] = str(write_wtf(tmp_path / "loop.wtf", [HOME, [0.3, *HOME[1:]], HOME]))
    ctrl = pt.PoseTeleopController.from_config(arm, cfg, mapping=pt.device_frame_mapping, homing_time=0.2)
    goals = []
    set_goal = hebi.arm.Arm.set_goal
    monkeypatch.setattr(hebi.arm.Arm, "set_goal", lambda self, goal: (goals.append(goal), set_goal(self, goal))[1])
    started(ctrl)

    def inputs(**kw):
        return pt.PoseInputs(xyz=np.zeros(3), rot=np.eye(3), **kw)

    assert wait_for(ctrl, pt.PoseIdleState, feed=inputs)
    assert wait_for(ctrl, pt.PosePlaybackState, feed=lambda: inputs(playback=True))
    # Approach the first waypoint, then replay the file from the top each time it finishes
    assert run_until(lambda: goals.count(ctrl.playback_goal) >= 2, lambda t: (ctrl.receive_inputs(inputs(playback=True)), time.sleep(0.02)))
    assert wait_for(ctrl, pt.PoseIdleState, feed=inputs), "playback off: back to Idle"

    assert wait_for(ctrl, pt.PosePlaybackState, feed=lambda: inputs(playback=True))
    assert wait_for(ctrl, ArmHomingState, feed=lambda: inputs(playback=True, home=True))


def test_playback_input_is_ignored_without_a_playback_file(imitation, lookup, started):
    from kits.arms import pose_teleop as pt

    arm, cfg = imitated_arm(imitation, lookup, ARMS_CONFIG / "A-2580-06.cfg.yaml")
    ctrl = started(pt.PoseTeleopController.from_config(arm, cfg, mapping=pt.device_frame_mapping))

    def inputs(**kw):
        return pt.PoseInputs(xyz=np.zeros(3), rot=np.eye(3), **kw)

    assert wait_for(ctrl, pt.PoseIdleState, feed=inputs)
    assert not wait_for(ctrl, pt.PosePlaybackState, timeout_s=0.5, feed=lambda: inputs(playback=True))


def test_ar_main_parser_buttons(fake_mobile_io):
    """A4: the standalone AR demo read the lock button's state as the toggle, and the grip button as the lock."""
    from kits.arms.ar_control_sm import parse_mobile_feedback

    fake_mobile_io.press(b5=1)  # unlock (toggle on)
    inputs = parse_mobile_feedback(fake_mobile_io)
    assert inputs.active
    assert not inputs.gripper_closed

    fake_mobile_io.press(b5=1, b7=1)  # still unlocked, close gripper
    inputs = parse_mobile_feedback(fake_mobile_io)
    assert inputs.active
    assert inputs.gripper_closed

    fake_mobile_io.press(b5=0)  # lock
    inputs = parse_mobile_feedback(fake_mobile_io)
    assert not inputs.active


def test_ar_invalid_phone_orientation_is_nan(fake_mobile_io):
    """An invalid orientation must hold the arm (NaN pose is skipped), not track a made-up identity pose."""
    from kits.arms.ar_control_sm import parse_mobile_feedback

    fake_mobile_io.orientation = [0.0, 0.0, 0.0, 0.0]  # zero-norm quaternion: not a rotation
    assert np.all(np.isnan(parse_mobile_feedback(fake_mobile_io).rot))


def test_mobile_io_pose_device(fake_mobile_io):
    import json

    from kits.arms.ar_control_sm import LAYOUT_FILE, mobile_io_pose_device
    from kits.arms.arm_controller import CLEAR_FAULT_LABEL, ArmOvertorqueState
    from kits.common.input_device import InputDevice
    from kits.common.mobile_io import compose_layout

    handlers = []
    controller = SimpleNamespace(add_transition_handler=handlers.append)
    device = mobile_io_pose_device(fake_mobile_io, controller)
    assert isinstance(device, InputDevice)
    sent = []
    fake_mobile_io.send_layout = lambda *, layout: sent.append(layout) or True

    device.attach(controller)
    device.start()
    widgets = json.loads(LAYOUT_FILE.read_text(encoding="utf-8"))
    assert sent == [compose_layout(widgets, "", "transparent")], "start() sends the layout file"
    assert not [c for c in fake_mobile_io.calls if c[0] in ("resetUI", "set_button_label", "set_button_mode")]
    modes = {w["channels"][0]: w["parameters"].get("mode") for w in widgets}
    assert modes == {"b1": "momentary", "b5": "toggle", "b7": "toggle", "b8": "momentary", "text1": None}

    fake_mobile_io.press(b5=1)
    inputs = device.poll()
    assert inputs.active and not device.quit_requested

    for handler in handlers:
        handler(None, object.__new__(ArmOvertorqueState))
    device.flush()
    assert fake_mobile_io.calls[-1][0] == "set_button_label" and fake_mobile_io.calls[-1][1][:2] == (1, CLEAR_FAULT_LABEL)

    fake_mobile_io.press(b8=1)
    assert device.poll() is None and device.quit_requested
    device.close()
    assert ("add_text", ("Demo stopped.",)) in fake_mobile_io.calls[-2:], "close() says the demo stopped"


def test_ar_idle_input_stops_an_arm_that_is_tracking():
    """The idle input is a placeholder pose: a tracking arm would follow it. It must stop tracking."""
    from kits.arms import pose_teleop as pt

    ctrl = fake_arm_controller(fake_gripper(1.0))
    teleop = pt.PoseTeleopState(ctrl)
    targets = []
    teleop.compute_target = lambda inputs: targets.append(inputs)
    for _ in range(3):
        teleop.receive_inputs(0.0, pt.PoseInputs.idle())
    assert isinstance(teleop.update(0.0), pt.PoseIdleState)
    assert targets == [] and ctrl.moves == [], "no new target"
    assert ctrl.gripper.state == 1.0, "the gripper is left alone"

    idle = pt.PoseIdleState(ctrl)
    idle.receive_inputs(0.0, pt.PoseInputs.idle())
    assert idle.update(0.0) is None, "and it doesn't start again"


def test_idle_starts_tracking_only_once_active_has_been_seen_off():
    """A button held through startup, homing or a dropout mustn't start tracking: Idle waits for it to be let go."""
    from kits.arms import pose_teleop as pt

    def fk(position, xyz_out, orientation_out):
        xyz_out[:] = 0.0
        orientation_out[:] = np.eye(3)

    ctrl = fake_arm_controller(fake_gripper(0.0))
    ctrl.arm = SimpleNamespace(FK=fk)
    ctrl.current_position = lambda: np.zeros(6)

    def feed(idle, active):
        idle.receive_inputs(0.0, pt.PoseInputs(xyz=np.zeros(3), rot=np.eye(3), active=active))
        return idle.update(0.0)

    idle = pt.PoseIdleState(ctrl)
    assert feed(idle, True) is None and feed(idle, True) is None, "held on entry: no tracking"
    assert feed(idle, False) is None
    assert isinstance(feed(idle, True), pt.PoseTeleopState), "pressed again: track"

    idle = pt.PoseIdleState(ctrl)
    assert feed(idle, False) is None
    assert isinstance(feed(idle, True), pt.PoseTeleopState)


# ---------------------------------------------------------------- ex_leader_follower


def test_leader_follower_idle_holds(imitation, lookup):
    """A1: Idle re-commands the follower with add_waypoint(position=...) and no `t`.
    Also, the first update with no Mobile IO input read an attribute that was never set."""
    from kits.arms.ex_leader_follower import FollowerControlState, LeaderFollowerControl, LeaderFollowerInputs

    # One config object per arm: create_from_config consumes the config's plugin entries.
    leader_cfg = hebi.config.load_config(str(ARMS_CONFIG / "A-2085-06.cfg.yaml"))
    follower_cfg = hebi.config.load_config(str(ARMS_CONFIG / "A-2085-06.cfg.yaml"))
    leader_family, follower_family = unique_family("leader"), unique_family("follower")
    imitation([(f, n) for f in (leader_family, follower_family) for n in leader_cfg.names])
    leader_cfg.families = [leader_family]
    follower_cfg.families = [follower_family]
    leader = hebi.arm.create_from_config(leader_cfg, lookup)
    follower = hebi.arm.create_from_config(follower_cfg, lookup)

    ctrl = LeaderFollowerControl(leader, follower, home_pose=HOME, homing_time=0.3)
    ctrl.update(time.time(), None)  # no Mobile IO sample yet

    assert run_until(lambda: ctrl.state is FollowerControlState.IDLE, lambda t: ctrl.update(t, LeaderFollowerInputs()))
    ctrl.update(time.time(), LeaderFollowerInputs())
    assert follower.trajectory is not None


# ---------------------------------------------------------------- Rosie


def test_rosie_gripper_efforts_match_config(imitation, lookup):
    """A5: rosie_utils.setup_arm read gripper_open_effort into the close effort and vice versa."""
    from kits.rosie.rosie_utils import setup_arm

    cfg = hebi.config.load_config(str(REPO_ROOT / "kits" / "rosie" / "config" / "rosie-t.cfg.yaml"))
    family = unique_family("rosie")
    imitation([(family, name) for name in [*cfg.names, "gripperSpool"]])
    cfg.families = [family]

    arm, gripper = setup_arm(cfg, lookup)
    assert arm is not None and gripper is not None
    gripper.close()
    assert np.isclose(gripper.command.effort[0], cfg.user_data["gripper_close_effort"])
    gripper.open()
    assert np.isclose(gripper.command.effort[0], cfg.user_data["gripper_open_effort"])
