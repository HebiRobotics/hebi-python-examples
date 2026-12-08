"""Tready joystick arm demo (kits/tready/treaded_base_arm_joystick_control.py): its Mobile IO layouts and arm."""

import json
from types import SimpleNamespace

import numpy as np
import pytest
from tready_support import CONFIG_DIR, ArmDemo, assert_no_motion, fake_gripper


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
    demo.device.voltage = 33.0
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
    demo.poll(dt=demo.device.LAYOUT_RETRY_S)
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


@pytest.mark.parametrize("use_gripper", [True, False])
def test_joystick_arm_held_input_keeps_the_arm_where_it_is(use_gripper):
    from kits.arms.joystick_control_sm_legacy import ArmControlState, ArmJoystickControl, ArmJoystickInputs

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
