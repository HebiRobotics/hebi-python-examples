"""Drive a Tready / Treadward base and jog its arm with Mobile IO joysticks.

    python -m kits.tready.treaded_base_arm_joystick_control tready.cfg.yaml tready-arm-A-2240-06G.cfg.yaml

Two layouts, swapped with the Arm / Drive button (b3). The driving layout drives the base, with Torque mode on b2. The
arm layout jogs the arm with both joysticks and the Wrist / Z sliders, and holds the base still. The reset button homes
the base on the driving layout and the arm on the arm layout.
"""

from __future__ import annotations

import typing

import hebi
import numpy as np

from kits.arms.joystick_control_sm import ArmJoystickController, ArmJoystickInputs

from .demo_runner import LAYOUT_DIR, create_arm, create_base_controller, load_config, parse_args, run
from .mobile_io_manager import LayoutConfig, MobileIOModes, MobileIOUpdater, update_drive_mode, update_startup_mode
from .treaded_base import TreadyStartupState, TreadyTeleopState
from .treaded_base_core import TreadyInputs
from .tready_utils import wait_for_mobile_io

if typing.TYPE_CHECKING:
    from collections.abc import Callable
    from pathlib import Path

    from hebi._internal.mobile_io import MobileIO

# Speed limits for the arm, per control cycle: xyz in meters, rotations in radians
ARM_XYZ_SCALE = 0.1
ARM_ROTATE_SCALE = 0.25
ARM_WRIST_SCALE = 0.4

ARM_BTN = 3
TORQUE_BTN = 2
GRIPPER_BTN = 4
QUIT_BTN = 8


def parse_arm_controls(m: MobileIO) -> ArmJoystickInputs:
    """Parse the arm layout's controls into arm inputs"""

    # Axes can read NaN right after a layout is sent, before the phone reports them: treat that as no input
    def axis(i):
        return float(np.nan_to_num(m.get_axis_state(i), nan=0.0, posinf=0.0, neginf=0.0))

    return ArmJoystickInputs(
        home=bool(m.get_button_state(1)),
        delta_xyz=[ARM_XYZ_SCALE * axis(8), -ARM_XYZ_SCALE * axis(7), ARM_XYZ_SCALE * axis(4)],
        delta_rot_xyz=[ARM_ROTATE_SCALE * axis(2), -ARM_ROTATE_SCALE * axis(1), ARM_WRIST_SCALE * axis(3)],
        gripper_toggle=m.get_button_diff(GRIPPER_BTN) == 1,
    )


def drive_switch(m: MobileIO):
    # Torque mode needs the flipper sliders, so the arm layout is not available while Torque is on
    if m.get_button_diff(ARM_BTN) == -1 and not m.get_button_state(TORQUE_BTN):
        return MobileIOModes.ARM


def arm_switch(m: MobileIO):
    if m.get_button_diff(ARM_BTN) == -1:
        return TreadyTeleopState


def parse_drive(m: MobileIO):
    # Rear Up / Flatten are not on this layout: button 3 is Arm
    return update_drive_mode(m, rear_up_btn=None, flatten_btn=None)[0], ArmJoystickInputs.idle()


def parse_arm(m: MobileIO):
    # The base holds still: only Quit is read for it
    return TreadyInputs(quit=bool(m.get_button_state(QUIT_BTN))), parse_arm_controls(m)


def parse_startup_mode(m: MobileIO):
    (base_inputs,) = update_startup_mode(m)
    return base_inputs, ArmJoystickInputs.idle()


def make_teleop_layout_configs(drive_layout: Path, arm_layout: Path, gripper_ring: Callable | None = None):
    """The layout configs for driving and for the arm, which swap with the Arm / Drive button (b3).

    The driving layout only has the Arm button for the arm. The arm layout has every arm control and holds the base
    still. Button 3 is momentary on both layouts and switches when it is released. A button still being touched when a
    different layout loads stays on, so switching on the press would bring the new layout up with its button on, and a
    toggle can't signal a release. The Gripper button is momentary too: each press toggles the gripper, so sending a
    layout again can't move it. ``gripper_ring`` says whether to light its ring.
    """
    return {
        TreadyTeleopState: LayoutConfig(drive_layout, parse_drive, drive_switch),
        MobileIOModes.ARM: LayoutConfig(arm_layout, parse_arm, arm_switch, gripper_ring),
    }


if __name__ == "__main__":
    args = parse_args("Drive a treaded base and jog its arm with joysticks", arm_config="Arm config, e.g. tready-arm-A-2240-06G.cfg.yaml")
    base_cfg = load_config(args.base_config)
    arm_cfg = load_config(args.arm_config)
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    m = wait_for_mobile_io(lookup, base_cfg.families[0])
    print("mobileIO device found.")
    base_control = create_base_controller(base_cfg, lookup)
    arm, gripper = create_arm(arm_cfg, lookup)
    arm_control = ArmJoystickController.from_config(arm, arm_cfg, gripper)

    # The Gripper button only exists when the arm has a gripper
    if gripper is None:
        arm_layout, gripper_ring = "TreadwardJoystickArmControlsController.json", None
    else:
        arm_layout = "TreadwardJoystickArmControlsGripperController.json"

        def gripper_ring():
            return {GRIPPER_BTN: gripper.state == 1.0}

    updater = MobileIOUpdater(
        m,
        {
            TreadyStartupState: (LAYOUT_DIR / "TreadwardStartupController.json", parse_startup_mode),
            **make_teleop_layout_configs(LAYOUT_DIR / "TreadwardJoystickArmController.json", LAYOUT_DIR / arm_layout, gripper_ring),
        },
        quit_button=QUIT_BTN,
        other_idle_inputs=(ArmJoystickInputs.idle(),),
        # A dropout or E-stop must not change which controls are under the operator's fingers
        alternates={TreadyTeleopState: (MobileIOModes.ARM,)},
    )
    updater.attach(base_control)

    run(updater, [base_control, arm_control], log=not args.no_log)
