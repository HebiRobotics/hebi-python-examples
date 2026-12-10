"""Jogging a Tready's arm with sticks: the speeds and directions every Tready joystick arm demo shares.

Each demo's parser reads its own channels (a Mobile IO's joysticks and slider, a gamepad's sticks,
triggers and bumpers) and passes them to :func:`jog_inputs`, so the arm moves the same way
whichever device drives it.
"""

from __future__ import annotations

from kits.arms.joystick_control_sm import ArmJoystickInputs

# Speed limits for the arm, per control cycle: x, y and z in meters, rotations in radians
ARM_XY_SCALE = 0.1
# Up and down 15% slower than x and y: z at the full speed felt too fast in testing
ARM_Z_SCALE = 0.85 * ARM_XY_SCALE
ARM_ROTATE_SCALE = 0.25
ARM_WRIST_SCALE = 0.4


def jog_inputs(
    *,
    forward: float,
    right: float,
    up: float,
    tilt_up: float,
    tilt_right: float,
    twist: float,
    home: bool = False,
    gripper_toggle: bool = False,
) -> ArmJoystickInputs:
    """Arm inputs from controls in [-1, 1], each positive the way its name says.

    :param forward: Move the end effector forward (+x).
    :param right: Move it right (-y).
    :param up: Move it up (+z).
    :param tilt_up: The rotating stick pushed up: rotate about +x.
    :param tilt_right: The rotating stick pushed right: rotate about -y.
    :param twist: Turn the wrist (about +z).
    """
    return ArmJoystickInputs(
        home=home,
        gripper_toggle=gripper_toggle,
        delta_xyz=[ARM_XY_SCALE * forward, -ARM_XY_SCALE * right, ARM_Z_SCALE * up],
        delta_rot_xyz=[ARM_ROTATE_SCALE * tilt_up, -ARM_ROTATE_SCALE * tilt_right, ARM_WRIST_SCALE * twist],
    )
