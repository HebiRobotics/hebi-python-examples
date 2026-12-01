"""Treaded base controller (kits/tready/treaded_base_core.py) against an imitated Tready, plus Mobile IO parsing."""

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


# ---------------------------------------------------------------- joystick-arm demo parsing


@pytest.fixture
def arm_demo(fake_mobile_io):
    """A MobileIOUpdater with the demo's drive and arm layouts, starting on the driving layout like Teleop does."""
    from kits.tready.mobile_io_manager import MobileIOModes, MobileIOUpdater
    from kits.tready.treaded_base import TreadyTeleopState
    from kits.tready.treaded_base_arm_joystick_control import make_teleop_parsers

    def build(use_gripper=False):
        parse_drive, parse_arm = make_teleop_parsers(lambda key: updater.switch_layout(key), use_gripper)
        updater = MobileIOUpdater(
            fake_mobile_io, {TreadyTeleopState: ("drive.json", parse_drive), MobileIOModes.ARM: ("arm.json", parse_arm)}
        )
        updater.switch_layout(TreadyTeleopState)
        fake_mobile_io.calls.clear()
        return updater, lambda: updater.active_parser(fake_mobile_io), None

    return build


def _on_arm_layout(updater):
    return updater.active_parser.__name__ == "parse_arm"


def test_joystick_arm_torque_button_reaches_base_inputs(fake_mobile_io, arm_demo):
    """The Torque button (b2) was never read by the joystick-arm demo, so torque mode could not be entered."""
    _, parse, _ = arm_demo()
    fake_mobile_io.press(b2=1)
    base, arm = parse()
    assert base.torque_mode and base.torque_toggle
    assert any(name == "set_snap" for name, _ in fake_mobile_io.calls)
    # Torque mode puts roll/pitch/etc on sliders 3-6: they must not drive the arm
    fake_mobile_io.axes.update({3: 1.0, 4: 1.0, 5: 1.0, 6: 1.0})
    _, arm = parse()
    assert list(arm.delta_xyz) == [0, 0, 0] and list(arm.delta_rot_xyz) == [0, 0, 0]


def test_joystick_arm_drive_layout_has_no_arm_controls(fake_mobile_io, arm_demo):
    """On the driving layout only the Arm toggle is an arm control: translate, Z, wrist, rotate and Home do nothing."""
    updater, parse, _ = arm_demo()
    fake_mobile_io.axes.update({1: 0.3, 2: 0.4, 3: 0.5, 4: -0.25, 5: 0.1, 6: 0.2, 7: 1.0, 8: 1.0})
    base, arm = parse()
    assert base.flippers == [0.5, -0.25, 0.1, 0.2]
    assert list(arm.delta_xyz) == [0, 0, 0] and list(arm.delta_rot_xyz) == [0, 0, 0]
    fake_mobile_io.press(b1=1)
    base, arm = parse()
    assert base.home and not arm.home
    assert not _on_arm_layout(updater)


def test_joystick_arm_button_swaps_layouts_and_moves_controls_to_arm(fake_mobile_io, arm_demo):
    from kits.tready.treaded_base_arm_joystick_control import ARM_ROTATE_SCALE, ARM_WRIST_SCALE, ARM_XYZ_SCALE

    updater, parse, _ = arm_demo()
    fake_mobile_io.press(b3=1)
    fake_mobile_io.axes.update({1: 0.3, 2: 0.4, 3: -1.0, 4: 1.0, 7: 0.5, 8: -0.5})
    parse()
    assert _on_arm_layout(updater)
    assert any(name == "send_layout" for name, _ in fake_mobile_io.calls)
    fake_mobile_io.press()  # the next sample: the Arm press is no longer new
    base, arm = parse()
    # The base holds still: no motion, no flipper sliders, no Home
    assert base.flippers == [0.0] * 4 and base.base_motion.x == 0 and base.base_motion.rz == 0 and not base.home
    # Slider 4 is Z, slider 3 is Wrist, the right joystick translates, the left joystick rotates
    assert list(arm.delta_xyz) == pytest.approx([-0.5 * ARM_XYZ_SCALE, -0.5 * ARM_XYZ_SCALE, ARM_XYZ_SCALE])
    assert list(arm.delta_rot_xyz) == pytest.approx([0.4 * ARM_ROTATE_SCALE, -0.3 * ARM_ROTATE_SCALE, -ARM_WRIST_SCALE])
    # Home is the arm's, and the Quit button still reaches the base
    fake_mobile_io.press(b1=1)
    base, arm = parse()
    assert arm.home and not base.home
    fake_mobile_io.press(b8=1)
    assert parse()[0].quit
    # Switching back sends the driving layout and releases the arm
    fake_mobile_io.press(b3=0, b1=0, b8=0)  # the new layout resets the toggles
    fake_mobile_io.press(b3=1)  # the Drive button, which is also button 3
    fake_mobile_io.calls.clear()
    base, arm = parse()
    assert not _on_arm_layout(updater)
    assert any(name == "send_layout" for name, _ in fake_mobile_io.calls)
    assert list(arm.delta_xyz) == [0, 0, 0]


def test_joystick_arm_layout_unavailable_in_torque_mode(fake_mobile_io, arm_demo):
    updater, parse, _ = arm_demo()
    fake_mobile_io.press(b2=1, b3=1)
    base, arm = parse()
    assert base.torque_mode and not _on_arm_layout(updater)
    assert not any(name == "send_layout" for name, _ in fake_mobile_io.calls)
    assert list(arm.delta_xyz) == [0, 0, 0]


def test_joystick_arm_transition_back_to_teleop_returns_to_driving_layout(fake_mobile_io, arm_demo):
    """After an E-stop or disconnect the base re-sends the Teleop layout: the arm layout must not stay selected."""
    from kits.tready.treaded_base import TreadyTeleopState

    updater, parse, _ = arm_demo()
    fake_mobile_io.press(b3=1)
    parse()
    assert _on_arm_layout(updater)
    updater.switch_layout(TreadyTeleopState)  # what base_transition_handler queues
    assert not _on_arm_layout(updater)


def test_joystick_arm_gripper_state_held_across_layouts(fake_mobile_io, arm_demo):
    updater, parse, _ = arm_demo(use_gripper=True)
    assert not parse()[1].gripper_closed
    fake_mobile_io.press(b3=1)  # Arm: enter the arm layout
    assert not parse()[1].gripper_closed and _on_arm_layout(updater)
    fake_mobile_io.press(b4=1)  # close the gripper
    assert parse()[1].gripper_closed
    fake_mobile_io.press(b3=0)
    fake_mobile_io.press(b3=1)  # Drive
    assert parse()[1].gripper_closed and not _on_arm_layout(updater)
    fake_mobile_io.press(b4=0)  # the new layout resets the toggles, but the gripper stays closed
    assert parse()[1].gripper_closed
    fake_mobile_io.calls.clear()
    fake_mobile_io.press(b3=0)
    fake_mobile_io.press(b3=1)  # back into the arm layout: the Gripper toggle shows the held state
    assert parse()[1].gripper_closed and _on_arm_layout(updater)
    assert ("set_button_output", (4, 1)) in fake_mobile_io.calls
    fake_mobile_io.press(b4=1)  # first tap on the reset toggle opens it again
    assert not parse()[1].gripper_closed


def test_joystick_arm_without_gripper_ignores_gripper_button(fake_mobile_io, arm_demo):
    updater, parse, _ = arm_demo()
    fake_mobile_io.press(b3=1)
    parse()
    fake_mobile_io.press(b4=1)
    assert not parse()[1].gripper_closed and _on_arm_layout(updater)


def test_joystick_arm_speed_limits_are_slow():
    """A coworker reported a rapid rotation of the arm into a flipper from the rotate joystick."""
    from kits.tready.treaded_base_arm_joystick_control import ARM_ROTATE_SCALE, ARM_WRIST_SCALE, ARM_XYZ_SCALE

    assert ARM_XYZ_SCALE <= 0.1 and ARM_ROTATE_SCALE <= 0.25 and ARM_WRIST_SCALE <= 0.4


def test_arm_home_position_is_centred():
    """Arm CoM and end effector sit on the arm's centreline at about J1=0.14 rad (computed from the arm HRDF)."""
    import hebi

    cfg = hebi.config.load_config(str(CONFIG_DIR / "tready-arm-A-2240-06G.cfg.yaml"))
    assert abs(cfg.user_data["home_position"][0] - 0.14) < 0.03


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
    from kits.arms.ar_control_sm import ArmControlState, ArmMobileIOControl
    from kits.tready.treaded_base_arm_io_control import IDLE_ARM_INPUTS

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
        ctrl.update(ctrl.last_cmd_t + 0.01, IDLE_ARM_INPUTS)
    assert ctrl.state is ArmControlState.IDLE
    assert targets == [], "no new target was computed"
    assert len(goals) == 1, "just the goal that holds where it is"
    assert gripper.state == 1.0, "the gripper is left alone"
