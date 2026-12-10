"""Drive a Tready / Treadward base from a tablet and jog its arm with a gamepad.

    python -m kits.tready.treaded_base_arm_gamepad_control tready.cfg.yaml tready-arm-A-2240-06G.cfg.yaml

The tablet shows the startup and drive layouts of a base with no payload (as ``treaded_base.py``), and its quit
button ends the demo. Its status also shows the arm's state. The gamepad, a gamepadIO in the robot's family (the base
config's), jogs the arm. The arm config's ``gamepad_family`` and ``gamepad_name`` user_data override its family and name:

=============== =====================================
Left stick      x (up: forward) and y (left: left)
Triggers        z: right up, left down
Right stick     roll and pitch
Bumpers         wrist: right turns positive
A (b1)          toggle the gripper
Y (b4)          home the arm, or clear a torque fault
=============== =====================================

Nothing moves on startup. If the tablet drops out, the arm holds too; if only the gamepad drops out, only the arm
holds. Both resume when their inputs come back.
"""

from __future__ import annotations

import math
import typing

import hebi

from kits.arms.arm_controller import ArmHomingState, ArmOvertorqueState, create_arm
from kits.arms.joystick_control_sm import ArmJoystickController, ArmJoystickInputs, JoystickTeleopState
from kits.common.config import user_data
from kits.common.gamepad import GamepadDevice
from kits.common.input_device import DeviceGroup, run
from kits.common.mobile_io import wait_for_mobile_io
from kits.common.state_machine import DisconnectedState

from .arm_jog import jog_inputs
from .demo_runner import create_base_controller, drive_mobile_io, load_config, log_dir, parse_args

if typing.TYPE_CHECKING:
    from hebi._internal.mobile_io import MobileIO

    from kits.common.mobile_io import MobileIODevice

# Stick and trigger readings this close to 0 count as 0, so the arm doesn't creep when nothing is touched
DEADZONE = 0.1

# The name a gamepadIO reports
GAMEPAD_NAME = "gamepadIO"

# gamepadIO channels
LEFT_X, LEFT_Y = 1, 2
RIGHT_X, RIGHT_Y = 7, 8
LEFT_TRIGGER, RIGHT_TRIGGER = 5, 6  # 0 released, 1 fully pressed
GRIPPER_BTN = 1  # A
HOME_BTN = 4  # Y
LEFT_BUMPER, RIGHT_BUMPER = 5, 6


def deadzone(value: float, width: float = DEADZONE) -> float:
    """``value`` (in [-1, 1]) with readings within ``width`` of 0 as 0, and the rest rescaled to start from 0. NaN is 0."""
    if math.isnan(value) or abs(value) <= width:
        return 0.0
    return math.copysign((abs(value) - width) / (1.0 - width), value)


def gamepad_address(base_cfg: hebi.config.HebiConfig, arm_cfg: hebi.config.HebiConfig) -> tuple[str, str]:
    """The gamepad's family and name: the robot's family (the base config's) and ``GAMEPAD_NAME``, unless the arm config's
    ``gamepad_family`` / ``gamepad_name`` user_data say otherwise."""
    family = user_data(arm_cfg, "gamepad_family", default=base_cfg.families[0])
    return family, user_data(arm_cfg, "gamepad_name", default=GAMEPAD_NAME)


def parse_gamepad(m: MobileIO) -> ArmJoystickInputs:
    """The gamepad's sticks, triggers and buttons as arm inputs. See the module docstring for the mapping."""

    def axis(i: int) -> float:
        return deadzone(m.get_axis_state(i))

    def held(i: int) -> int:
        return int(bool(m.get_button_state(i)))

    return jog_inputs(
        forward=axis(LEFT_Y),
        right=axis(LEFT_X),
        up=axis(RIGHT_TRIGGER) - axis(LEFT_TRIGGER),
        tilt_up=axis(RIGHT_Y),
        tilt_right=axis(RIGHT_X),
        twist=held(RIGHT_BUMPER) - held(LEFT_BUMPER),
        home=bool(held(HOME_BTN)),
        gripper_toggle=m.get_button_diff(GRIPPER_BTN) == 1,
    )


def show_arm_status(tablet: MobileIODevice, arm_control: ArmJoystickController) -> None:
    """Show the arm's state on the tablet's "Arm" status line: the gamepad has no screen."""

    def on_transition(controller, new_state):
        match new_state:
            case ArmHomingState():
                tablet.set_status("Homing...", line="Arm")
            case JoystickTeleopState():
                tablet.set_status("Ready for the gamepad (Y: home)", line="Arm")
            case ArmOvertorqueState():
                tablet.set_status("Torque limit exceeded: press Y to clear", line="Arm")
            case DisconnectedState():
                tablet.set_status("No gamepad input: holding", line="Arm")

    arm_control.add_transition_handler(on_transition)


if __name__ == "__main__":
    args = parse_args(
        "Drive a treaded base from a tablet and jog its arm with a gamepad", arm_config="Arm config, e.g. tready-arm-A-2240-06G.cfg.yaml"
    )
    base_cfg = load_config(args.base_config)
    arm_cfg = load_config(args.arm_config)
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    m_tablet = wait_for_mobile_io(lookup, base_cfg.families[0])
    m_gamepad = wait_for_mobile_io(lookup, *gamepad_address(base_cfg, arm_cfg))
    base_control = create_base_controller(base_cfg, lookup)
    arm, gripper = create_arm(arm_cfg, lookup)
    arm_control = ArmJoystickController.from_config(arm, arm_cfg, gripper)

    tablet = drive_mobile_io(m_tablet)
    show_arm_status(tablet, arm_control)
    # The tablet paces the loop; without it the arm holds too (required). The tablet's device returns a 1-tuple, as for
    # run([base_control], ...); the gamepad's returns the arm's inputs.
    device = DeviceGroup((tablet, 1), GamepadDevice(m_gamepad, parse_gamepad), required=tablet)

    run([base_control, arm_control], device, log_dir=log_dir(args))
