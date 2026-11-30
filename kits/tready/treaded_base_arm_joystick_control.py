from __future__ import annotations

import time
import datetime
import sys
from pathlib import Path

import numpy as np
import hebi

from kits.arms.joystick_control_sm import (
    ArmJoystickControl,
    ArmJoystickInputs,
)
from .treaded_base_core import TreadedBaseController, TreadyEStopState, TreadyExitState, TreadyInputs
from .treaded_base import (
    TreadedBase,
    TreadyInitialState,
    TreadyStartupState,
    TreadyTeleopState,
)

from .mobile_io_manager import (
    MobileIOModes,
    MobileIOUpdater,
    update_drive_mode,
    update_startup_mode,
)

from .tready_utils import wait_for_mobile_io


import typing

if typing.TYPE_CHECKING:
    from typing import Callable
    from hebi._internal.mobile_io import MobileIO


def idle_arm_inputs():
    # Inputs that cause no arm behavior; sent while the Mobile IO is connected but has no arm controls
    return ArmJoystickInputs(home=False, delta_xyz=[0, 0, 0], delta_rot_xyz=[0, 0, 0], gripper_closed=False)


IDLE_ARM_INPUTS = idle_arm_inputs()


# Speed limits for the arm, per control cycle: xyz in meters, rotations in radians
ARM_XYZ_SCALE = 0.1
ARM_ROTATE_SCALE = 0.25
ARM_WRIST_SCALE = 0.4

ARM_BTN = 3
TORQUE_BTN = 2
GRIPPER_BTN = 4
QUIT_BTN = 8


def hold_arm_inputs(gripper_closed: bool = False):
    """Inputs that keep the arm where it is, with the gripper as it was last commanded"""
    return ArmJoystickInputs(home=False, delta_xyz=[0, 0, 0], delta_rot_xyz=[0, 0, 0], gripper_closed=gripper_closed)


def parse_arm_controls(m: MobileIO, gripper_closed: bool):
    """Parse the arm layout's controls into arm inputs"""

    # Axes can read NaN right after a layout is sent, before the phone reports them: treat that as no input
    def axis(i):
        return float(np.nan_to_num(m.get_axis_state(i), nan=0.0, posinf=0.0, neginf=0.0))

    return ArmJoystickInputs(
        home=bool(m.get_button_state(1)),
        delta_xyz=[ARM_XYZ_SCALE * axis(8), -ARM_XYZ_SCALE * axis(7), ARM_XYZ_SCALE * axis(4)],
        delta_rot_xyz=[ARM_ROTATE_SCALE * axis(2), -ARM_ROTATE_SCALE * axis(1), ARM_WRIST_SCALE * axis(3)],
        gripper_closed=gripper_closed,
    )


def make_teleop_parsers(switch_layout: Callable, use_gripper: bool = False):
    """Make the parsers for the driving layout and the arm layout, which swap with the Arm / Drive button (b3).

    The driving layout only has the Arm button for the arm. The arm layout has every arm control and holds the base
    still. ``switch_layout`` is ``MobileIOUpdater.switch_layout``. Button 3 is a toggle on both layouts, so a brief tap
    is not missed, and a new layout starts with its toggles off, so each press is a rising edge. The gripper state is
    kept here because the Gripper toggle resets whenever the layout changes.
    """
    gripper_closed = False

    def parse_drive(m: MobileIO):
        # Torque mode needs the flipper sliders, so the arm layout is not available while Torque is on
        if m.get_button_diff(ARM_BTN) == 1 and not m.get_button_state(TORQUE_BTN):
            switch_layout(MobileIOModes.ARM)
            if use_gripper:
                # Show the held gripper state on the new layout's Gripper toggle
                m.set_button_output(GRIPPER_BTN, int(gripper_closed))
            return TreadyInputs(), hold_arm_inputs(gripper_closed)

        # Rear Up / Flatten are not on this layout: button 3 is Arm
        return update_drive_mode(m, rear_up_btn=None, flatten_btn=None)[0], hold_arm_inputs(gripper_closed)

    def parse_arm(m: MobileIO):
        nonlocal gripper_closed
        if m.get_button_diff(ARM_BTN) == 1:
            switch_layout(TreadyTeleopState)
            return TreadyInputs(), hold_arm_inputs(gripper_closed)

        if use_gripper and m.get_button_diff(GRIPPER_BTN) != 0:
            gripper_closed = not gripper_closed
        # The base holds still: only Quit is read for it
        return TreadyInputs(quit=bool(m.get_button_state(QUIT_BTN))), parse_arm_controls(m, gripper_closed)

    return parse_drive, parse_arm


if __name__ == "__main__":
    lookup = hebi.Lookup()

    config_dir = Path(__file__).absolute().parent / "config"
    base_cfg = hebi.config.load_config(str(config_dir / sys.argv[1]))

    def arm_update_startup_mode(m):
        return (update_startup_mode(m)[0], IDLE_ARM_INPUTS)

    base_family = base_cfg.families[0]

    # mobileIO setup
    print("Looking for mobileIO device...")
    m = wait_for_mobile_io(lookup, base_family)

    print("mobileIO device found.")
    m.update()

    # Create Arm group
    config_file = config_dir / "tready-arm-A-2240-06G.cfg.yaml"
    arm_cfg = hebi.config.load_config(str(config_file))
    arm = hebi.arm.create_from_config(arm_cfg, lookup)

    if arm is None:
        if len(arm_cfg.families) == 1:
            families = [arm_cfg.families[0]] * len(arm_cfg.names)
        else:
            families = arm_cfg.families
        pairs = zip(families, arm_cfg.names)
        modules = [f"{p[0]}/{p[1]}" for p in pairs]
        raise RuntimeError("Could not find modules:\n" + "\n".join(modules))

    # The Gripper button only exists when the arm has a gripper
    use_gripper = arm.end_effector is not None

    layout_dir = config_dir / "layouts"
    teleop_layout = "TreadwardJoystickArmController.json"
    arm_layout = "TreadwardJoystickArmControlsGripperController.json" if use_gripper else "TreadwardJoystickArmControlsController.json"
    parse_drive, parse_arm = make_teleop_parsers(lambda key: updater.switch_layout(key), use_gripper)
    mio_demo_config = {
        TreadyStartupState: (layout_dir / "TreadwardStartupController.json", arm_update_startup_mode),
        TreadyTeleopState: (layout_dir / teleop_layout, parse_drive),
        MobileIOModes.ARM: (layout_dir / arm_layout, parse_arm),
    }
    updater = MobileIOUpdater(m, mio_demo_config, idle_inputs=(None, IDLE_ARM_INPUTS))

    base = TreadedBase.from_config(base_cfg)
    base_control = TreadedBaseController(
        base, TreadyInitialState, TreadyEStopState, TreadyExitState, max_base_speed=base_cfg.user_data["max_base_speed"]
    )
    base_control.namespace = "[Base] "

    home_pose = np.array(arm_cfg.user_data["home_position"])
    arm_control = ArmJoystickControl(
        arm,
        home_pose,
        homing_time=arm_cfg.user_data["homing_time"],
        use_gripper=use_gripper,
    )
    arm_control.namespace = "[Arm] "

    base_control._transition_handlers.append(updater.base_transition_handler)

    base_control._update_handlers.append(updater.update_voltage_reading)
    base_control._update_handlers.append(updater.update_torque_mode)
    base_control._update_handlers.append(updater.update_startup_msg_base)

    # can enable start logging here
    logging = True

    if logging:
        tready_log_dir = str(Path(__file__).parent / "logs")
        now = datetime.datetime.now()
        arm.group.start_log(tready_log_dir, f"arm_{now:%Y-%m-%d-%H-%M-%S}", mkdirs=True)
        base.group.start_log(tready_log_dir, f"base_{now:%Y-%m-%d-%H-%M-%S}", mkdirs=True)

    base_control.start()
    while base_control.running and arm_control.running:
        t = time.time()
        try:
            inputs = updater.parse_mobile_io_feedback(m)
            if inputs is None:
                base_inputs = None
                arm_inputs = None
            else:
                base_inputs = inputs[0]
                arm_inputs = inputs[1]

                if base_inputs is not None:
                    if base_inputs.quit:
                        break

                    base_control.receive_inputs(base_inputs)

            arm_control.update(t, arm_inputs)
            arm_control.send()

        except KeyboardInterrupt:
            break

    arm_control.stop()
    base_control.wait_for_shutdown(1)

    if logging:
        arm.group.stop_log()
