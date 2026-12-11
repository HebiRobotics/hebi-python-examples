"""Drive a Tready / Treadward base and control its arm by moving the phone (AR).

    python -m kits.tready.treaded_base_arm_io_control tready.cfg.yaml tready-arm-A-2240-06G.cfg.yaml

Drive layout: left joystick drives, sliders/height buttons move the flippers,
"Arm" toggles phone tracking, each press of "Gripper" toggles the gripper (its
ring is lit while closed), and the reset button homes both the base flippers
and the arm.
"""

from __future__ import annotations

import typing

import hebi

from kits.arms.ar_control_sm import phone_pose_inputs
from kits.arms.arm_controller import create_arm
from kits.arms.pose_teleop import PoseInputs, PoseTeleopController, device_frame_mapping
from kits.common.input_device import run
from kits.common.mobile_io import LayoutConfig, wait_for_mobile_io

from .demo_runner import LAYOUT_DIR, create_base_controller, load_config, log_dir, parse_args
from .treaded_base import TreadyStartupState, TreadyTeleopState
from .tready_mobile_io import TreadyMobileIO, update_drive_mode, update_startup_mode

if typing.TYPE_CHECKING:
    from hebi._internal.mobile_io import MobileIO

# TreadwardARArmController.json
BUTTONS = {"reset": 1, "torque": 2, "arm_unlock": 3, "gripper": 4, "height_up": 5, "recenter": 6, "height_down": 7, "quit": 8}


def parse_ar_arm(m: MobileIO) -> PoseInputs:
    """Arm inputs from the phone pose."""
    # Gripper is momentary, so a layout sent again (which resets every button) can't open or close it
    return phone_pose_inputs(m, lock=BUTTONS["arm_unlock"], home=BUTTONS["reset"], gripper=BUTTONS["gripper"], toggle_gripper=True)


def parse_startup_mode(m: MobileIO):
    (base_inputs,) = update_startup_mode(m)
    return base_inputs, PoseInputs.idle()


def parse_drive_mode(m: MobileIO):
    # Buttons 3/4 belong to the arm here, so no rear-up/flatten as in the base demo.
    (base_inputs,) = update_drive_mode(m, rear_up_btn=None, flatten_btn=None)
    return base_inputs, parse_ar_arm(m)


if __name__ == "__main__":
    args = parse_args(
        "Drive a treaded base and control its arm with phone AR tracking", arm_config="Arm config, e.g. tready-arm-A-2240-06G.cfg.yaml"
    )
    base_cfg = load_config(args.base_config)
    arm_cfg = load_config(args.arm_config)
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    m = wait_for_mobile_io(lookup, base_cfg.families[0])
    base_control = create_base_controller(base_cfg, lookup)
    arm, gripper = create_arm(arm_cfg, lookup)
    arm_control = PoseTeleopController.from_config(arm, arm_cfg, gripper, mapping=device_frame_mapping)

    def gripper_ring():
        return {BUTTONS["gripper"]: gripper.state == 1.0}

    device = TreadyMobileIO(
        m,
        {
            TreadyStartupState: LayoutConfig(LAYOUT_DIR / "TreadwardStartupController.json", parse_startup_mode),
            TreadyTeleopState: LayoutConfig(
                LAYOUT_DIR / "TreadwardARArmController.json", parse_drive_mode, button_outputs=None if gripper is None else gripper_ring
            ),
        },
        quit_button=BUTTONS["quit"],
        other_idle_inputs=(PoseInputs.idle(),),
    )

    run([base_control, arm_control], device, log_dir=log_dir(args))
