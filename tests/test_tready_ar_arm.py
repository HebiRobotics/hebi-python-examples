"""Tready AR arm demo (kits/tready/treaded_base_arm_io_control.py)."""

import numpy as np
from tready_support import fake_ar_arm, fake_gripper


def test_ar_arm_held_input_does_not_move_an_arm_that_is_tracking():
    """The AR demo's idle input didn't lock the arm: in teleop it tracked the placeholder phone pose. It was sent
    whenever a layout was unconfirmed."""
    from kits.arms.ar_control_sm_legacy import ArmControlState, ArmMobileIOControl, ArmMobileIOInputs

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
