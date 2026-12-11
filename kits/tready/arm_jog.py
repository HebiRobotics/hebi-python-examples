"""Jogging a Tready's arm with sticks: the speeds every Tready joystick arm demo shares.

Each demo's parser reads its own channels (a Mobile IO's joysticks and slider, a gamepad's sticks,
triggers and bumpers) and passes them to :func:`jog_inputs`, so the arm moves the same way
whichever device drives it. The directions are the arms kit's
(:func:`kits.arms.joystick_control_sm.jog_inputs`).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from kits.arms.joystick_control_sm import JogSpeeds
from kits.arms.joystick_control_sm import jog_inputs as arm_jog_inputs

if TYPE_CHECKING:
    from kits.arms.joystick_control_sm import ArmJoystickInputs

# Speed limits for the arm, per control cycle: x, y and z in meters, rotations in radians
ARM_XY_SCALE = 0.1
# Up and down 15% slower than x and y: z at the full speed felt too fast in testing
ARM_Z_SCALE = 0.85 * ARM_XY_SCALE
ARM_ROTATE_SCALE = 0.25
ARM_WRIST_SCALE = 0.4
SPEEDS = JogSpeeds(xy=ARM_XY_SCALE, z=ARM_Z_SCALE, rotate=ARM_ROTATE_SCALE, wrist=ARM_WRIST_SCALE)


def jog_inputs(**controls) -> ArmJoystickInputs:
    """:func:`kits.arms.joystick_control_sm.jog_inputs` at the Tready arm's ``SPEEDS``."""
    return arm_jog_inputs(speeds=SPEEDS, **controls)
