"""Rosie driven from a phone running Mobile IO: the pads drive the base, and AR tracking the arm, if there is one.

python -m kits.rosie.rosie_arm_io_control rosie-t.cfg.yaml
"""

from __future__ import annotations

import sys
import typing

import hebi

from kits.arms.ar_control_sm import phone_pose_inputs
from kits.arms.arm_controller import ArmHomingState, ArmOvertorqueState, show_clear_fault
from kits.arms.pose_teleop import (
    PoseIdleState,
    PoseInputs,
    PoseTeleopController,
    PoseTeleopState,
    device_frame_mapping,
)
from kits.common.config import add_config_argument, add_log_argument, config_arg_parser, load_config, log_dir
from kits.common.input_device import run
from kits.common.mobile_io import MobileIODevice, wait_for_mobile_io

from .rosie_base import CONFIG_DIR, LOG_DIR, chassis_velocity, find_rosie

if typing.TYPE_CHECKING:
    from collections.abc import Callable

    from hebi._internal.mobile_io import MobileIO

    from kits.bases.omni_base import ChassisVelocity


# Mobile IO layout: config/layouts/rosie.json, or rosie_base.json without an arm.
# The arm buttons are the AR arm demo's (ar_control_sm.py).
LAYOUT_DIR = CONFIG_DIR / "layouts"
RESET_POSE_BTN = 1
ARM_LOCK_BTN = 5
GRIPPER_CLOSE_BTN = 7
QUIT_DEMO_BTN = 8
SIDE_JOY = 1  # Left Pad Left/Right
FORWARD_JOY = 2  # Left Pad Up/Down
AR_XYZ_SCALE_SLIDER = 4
TURN_JOY = 7  # Right Pad Left/Right


def base_inputs(m: MobileIO) -> ChassisVelocity:
    """The left pad translates the base and the right pad turns it."""
    return chassis_velocity(m.get_axis_state(FORWARD_JOY), -m.get_axis_state(SIDE_JOY), -m.get_axis_state(TURN_JOY))


def arm_parser() -> Callable[[MobileIO], tuple[ChassisVelocity, PoseInputs]]:
    """A parser for the base and the arm.

    The lock button unlocks the arm to follow the phone in AR, scaled by the
    XYZ Scale slider (read while locked), and grip toggles the gripper.
    """
    ar_scaling = 1.0  # the layout's XYZ Scale slider starts at the top

    def parse(m: MobileIO) -> tuple[ChassisVelocity, PoseInputs]:
        nonlocal ar_scaling
        if m.get_button_state(ARM_LOCK_BTN):
            m.set_axis_value(AR_XYZ_SCALE_SLIDER, (2 * ar_scaling) - 1.0)
        else:
            ar_scaling = (m.get_axis_state(AR_XYZ_SCALE_SLIDER) + 1.0) / 2.0
            if ar_scaling < 0.1:
                ar_scaling = 0.0
        arm_inputs = phone_pose_inputs(m, lock=ARM_LOCK_BTN, home=RESET_POSE_BTN, gripper=GRIPPER_CLOSE_BTN, xyz_scaling=ar_scaling)
        return base_inputs(m), arm_inputs

    return parse


def rosie_mobile_io(m: MobileIO, arm_control: PoseTeleopController | None) -> MobileIODevice:
    """The phone driving Rosie: the base, and the arm if there is one, for ``run``.

    The layout comes from a file; only the home button's "Clear Fault" label,
    the status text and the LED change at runtime.
    """
    if arm_control is None:
        layout, parse = LAYOUT_DIR / "rosie_base.json", lambda m: (base_inputs(m),)
    else:
        layout, parse = LAYOUT_DIR / "rosie.json", arm_parser()
    device = MobileIODevice(m, layout, parse, quit_button=QUIT_DEMO_BTN, reset_ui_on_close=True)
    if arm_control is None:
        device.set_status("Robot Ready to Control", "green")
        return device
    device.set_status("", "yellow")  # the arm's states set the text

    def show_arm_status(controller, new_state):
        match new_state:
            case ArmHomingState():
                device.set_status("Robot Homing Sequence\nPlease wait...")
            case PoseIdleState():
                device.set_status("Robot Ready to Control", "green")
            case PoseTeleopState():
                # The parser holds the XYZ Scale slider while the arm follows the phone
                device.set_status("Arm active\nXYZ scale is locked", "green")
            case ArmOvertorqueState():
                device.set_status("Torque limit exceeded\nPress Clear Fault", "yellow")

    arm_control.add_transition_handler(show_arm_status)
    show_clear_fault(device, arm_control)
    return device


if __name__ == "__main__":
    parser = config_arg_parser("Rosie: omni base + AR-controlled arm", CONFIG_DIR)
    add_config_argument(parser, "config", "Rosie config, e.g. rosie-t.cfg.yaml")
    add_log_argument(parser, LOG_DIR)
    args = parser.parse_args()
    cfg = load_config(args.config, CONFIG_DIR)
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    m = wait_for_mobile_io(lookup, cfg.families[0])
    controllers = find_rosie(
        cfg, lookup, lambda arm, gripper: PoseTeleopController.from_config(arm, cfg, gripper, mapping=device_frame_mapping)
    )
    device = rosie_mobile_io(m, controllers[1] if len(controllers) > 1 else None)

    run(controllers, device, log_dir=log_dir(args, LOG_DIR))
    sys.exit(0)
