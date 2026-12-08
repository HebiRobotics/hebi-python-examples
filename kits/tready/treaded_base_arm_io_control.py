from __future__ import annotations

import datetime
import sys
import time
import typing
from pathlib import Path

import hebi
import numpy as np
from scipy.spatial.transform import Rotation as R

from kits.arms.ar_control_sm_legacy import ArmMobileIOControl, ArmMobileIOInputs
from kits.common.mobile_io import wait_for_mobile_io

from .mobile_io_manager_legacy import (
    MobileIOUpdater,
    update_drive_mode,
    update_startup_mode,
)
from .treaded_base_core_legacy import TreadedBaseController, TreadyEStopState, TreadyExitState
from .treaded_base_legacy import (
    TreadedBase,
    TreadyInitialState,
    TreadyStartupState,
    TreadyTeleopState,
)

if typing.TYPE_CHECKING:
    from hebi._internal.mobile_io import MobileIO


def update_ar_arm(m: MobileIO):
    # Drive buttons, joysticks, and sliders
    mapping = {
        "reset_pose_btn": 1,
        "arm_lock": 3,
        "gripper": 4,
    }

    try:
        # reorder quaternion components
        wxyz = m.orientation
        rotation = R.from_quat([*wxyz[1:], wxyz[0]]).as_matrix()
    except ValueError as e:
        print(f"Error getting orientation as matrix: {e}\n{m.orientation}")
        # Invalid pose: the arm holds position rather than tracking a made-up orientation
        rotation = np.full((3, 3), np.nan)

    arm_inputs = ArmMobileIOInputs(
        phone_pos=np.copy(m.position),
        phone_rot=rotation,
        lock_toggle=m.get_button_diff(mapping["arm_lock"]) != 0,
        locked=m.get_button_state(mapping["arm_lock"]) == 0,
        gripper_closed=m.get_button_state(mapping["gripper"]),
        home=m.get_button_state(mapping["reset_pose_btn"]),
    )

    return arm_inputs


if __name__ == "__main__":
    lookup = hebi.Lookup()

    config_dir = Path(__file__).absolute().parent / "config"
    base_cfg = hebi.config.load_config(str(config_dir / sys.argv[1]))

    def arm_update_startup_mode(m):
        return (update_startup_mode(m)[0], ArmMobileIOInputs.idle())

    def arm_update_drive_mode(m):
        base_input = update_drive_mode(m, rear_up_btn=None, flatten_btn=None)[0]
        arm_input = update_ar_arm(m)
        return (base_input, arm_input)

    # mobileIO setup
    print("Looking for mobileIO device...")
    m = wait_for_mobile_io(lookup, base_cfg.families[0])

    print("mobileIO device found.")
    m.update()

    layout_dir = config_dir / "layouts"
    updater = MobileIOUpdater(
        m,
        {
            TreadyStartupState: (layout_dir / "TreadwardStartupController.json", arm_update_startup_mode),
            TreadyTeleopState: (layout_dir / "TreadwardARArmController.json", arm_update_drive_mode),
        },
        quit_button=8,
        other_idle_inputs=(ArmMobileIOInputs.idle(),),
    )

    base = TreadedBase.from_config(base_cfg)
    base_control = TreadedBaseController(
        base, TreadyInitialState, TreadyEStopState, TreadyExitState, max_base_speed=base_cfg.user_data["max_base_speed"]
    )
    base_control.namespace = "[Base] "

    # Create Arm group
    arm_family = "Arm"
    config_file = config_dir / "tready-arm-A-2240-06G.cfg.yaml"
    cfg = hebi.config.load_config(str(config_file))
    arm = hebi.arm.create_from_config(cfg, lookup)
    gripper = None  # TODO: Reimplement the old behaviors for gripper loading
    # arm, gripper = setup_arm_6dof(lookup, arm_family, with_gripper=False)

    if arm is None:
        if len(cfg.families) == 1:
            families = [cfg.families[0]] * len(cfg.names)
        else:
            families = cfg.families
        pairs = zip(families, cfg.names)
        modules = [f"{p[0]}/{p[1]}" for p in pairs]
        raise RuntimeError("Could not find modules:\n" + "\n".join(modules))

    arm_control = ArmMobileIOControl(arm, gripper, traj_duration=0.5)
    arm_control.namespace = "[Arm] "
    arm_control.arm_ik_seed = np.array([0.3, 1.2, 2.2, 2.9, -1.57, 0])

    home_orientation = R.from_euler("z", np.pi / 2) * R.from_euler("x", np.pi)
    arm_control.set_arm_home(np.array([0.5, 0.0, 0.0]), home_orientation.as_matrix())

    base_control._transition_handlers.append(updater.base_transition_handler)

    base_control._update_handlers.append(updater.update_voltage_reading)
    base_control._update_handlers.append(updater.update_torque_mode)
    base_control._update_handlers.append(updater.update_startup_msg_base)

    # can enable start logging here
    logging = True

    if logging:
        tready_log_dir = str(Path(__file__).parent / "logs")
        now = datetime.datetime.now()
        arm.group.start_log(tready_log_dir, f"arm_{now:%Y-%m-%d-%H-%M-%S}")
        base.group.start_log(tready_log_dir, f"base_{now:%Y-%m-%d-%H-%M-%S}")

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
        base.group.stop_log()
