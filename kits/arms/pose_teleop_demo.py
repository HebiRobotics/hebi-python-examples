"""Control an arm's end effector from a phone (Mobile IO AR) or a HEBI haptic arm.

    python -m kits.arms.pose_teleop_demo A-2580-06G.cfg.yaml                              # phone
    python -m kits.arms.pose_teleop_demo A-2580-06G.cfg.yaml --haptic haptic.cfg.yaml     # haptic arm

Both use the same controller and states (``pose_teleop.py``): the arm holds
where it is on startup and only moves on user input. Only the device differs:

* **Phone** (default): the Mobile IO in the arm config's family. Unlock (lock
  button) to track the phone, lock to stop. See ``ar_control_sm.py``.
* **Haptic arm** (``--haptic HAPTIC_CONFIG``): hold the teleop button with the
  handle floating to track it; let go to stop. The handle renders force
  feedback. See ``kits/haptic/haptic_teleop.py``.

``--workspace FILE`` keeps the arm inside the file's limits with either device.
Its obstacles are only felt with the haptic arm.
"""

from __future__ import annotations

import argparse
from time import sleep
from typing import TYPE_CHECKING

import hebi

from kits.common.config import add_config_argument, config_arg_parser, find_config, load_config
from kits.common.input_device import run
from kits.common.mobile_io import wait_for_mobile_io
from kits.haptic.haptic_teleop import CONFIG_DIR as HAPTIC_CONFIG_DIR
from kits.haptic.haptic_teleop import create_arm_controller, open_haptic_device
from kits.haptic.sdf import load_workspace

from .ar_control_sm import mobile_io_pose_device
from .arm_controller import CONFIG_DIR, create_arm
from .pose_teleop import PoseTeleopController, device_frame_mapping

if TYPE_CHECKING:
    from collections.abc import Sequence


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = config_arg_parser("Control an arm from a phone (default) or a HEBI haptic arm", CONFIG_DIR, HAPTIC_CONFIG_DIR)
    add_config_argument(parser, "config", "Arm config, e.g. A-2580-06G.cfg.yaml")
    add_config_argument(parser, "haptic", "Use a haptic arm with this haptic config, e.g. haptic.cfg.yaml", option=True)
    parser.add_argument("--workspace", help="Workspace limits and obstacles, e.g. workspace_example.yaml")
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None):
    args = parse_args(argv)

    cfg = load_config(args.config, CONFIG_DIR)
    haptic_path = find_config(args.haptic, HAPTIC_CONFIG_DIR, CONFIG_DIR) if args.haptic else None
    limits, obstacles = load_workspace(str(find_config(args.workspace, HAPTIC_CONFIG_DIR, CONFIG_DIR)) if args.workspace else None)
    if obstacles and haptic_path is None:
        print("Note: workspace obstacles are only felt with --haptic; the phone uses only the limits.")

    lookup = hebi.Lookup()
    sleep(2)

    # Find all hardware before anything starts moving
    arm, gripper = create_arm(cfg, lookup)
    if haptic_path is not None:
        device = open_haptic_device(haptic_path, lookup, obstacles)
        # Haptic tuning: the haptic's base frame, elbow-up IK seed, short trajectories (see create_arm_controller)
        control = create_arm_controller(arm, cfg, gripper, workspace_limits=limits)
    else:
        m = wait_for_mobile_io(lookup, cfg.families[0])
        control = PoseTeleopController.from_config(arm, cfg, gripper, mapping=device_frame_mapping, workspace_limits=limits)
        device = mobile_io_pose_device(m, control)
    run(control, device)


if __name__ == "__main__":
    main()
