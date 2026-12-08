"""Control an arm by moving a phone running Mobile IO (AR tracking).

The state machine is shared with the haptic arm demo (``pose_teleop.py``):
the arm holds where it is on startup and only moves on user input. Unlock
(lock button) to start tracking the phone; lock again to stop.

    python -m kits.arms.ar_control_sm A-2580-06G.cfg.yaml

The phone is the device :func:`mobile_io_pose_device` builds, run by
``kits.common.input_device.run``. Its motion is measured in the phone's
frame at unlock (``device_frame_mapping``).
"""

from __future__ import annotations

from time import sleep
from typing import TYPE_CHECKING

import hebi
import numpy as np

from kits.common.config import add_config_argument, config_arg_parser, load_config
from kits.common.input_device import run
from kits.common.mobile_io import MobileIODevice, wait_for_mobile_io
from kits.common.utils import rotation_from_wxyz

from .arm_controller import CONFIG_DIR, create_arm, show_clear_fault
from .pose_teleop import PoseInputs, PoseTeleopController, device_frame_mapping

if TYPE_CHECKING:
    from hebi._internal.mobile_io import MobileIO
    from numpy.typing import NDArray


def phone_pose_inputs(
    m: MobileIO,
    *,
    lock: int,
    home: int,
    gripper: int | None = None,
    toggle_gripper: bool = False,
    xyz_scaling: float | NDArray[np.float64] = 1.0,
) -> PoseInputs:
    """The arm inputs from the phone's AR pose and its buttons, for any layout.

    :param lock: A toggle button: on = unlocked (``active``, tracking the phone), off = locked.
    :param home: Homes the arm (or clears an overtorque fault) while held.
    :param gripper: Closes the gripper while held or, with ``toggle_gripper``, toggles it on each press. A toggle
        suits a momentary button, which a layout sent again resets. ``None`` leaves the gripper as it is.
    :param xyz_scaling: Multiplies the phone's translation (see ``PoseInputs``).
    """
    return PoseInputs(
        xyz=np.copy(m.position),
        # NaN for an invalid orientation: the arm holds position rather than tracking a made-up one
        rot=rotation_from_wxyz(m.orientation),
        xyz_scaling=xyz_scaling,
        active=bool(m.get_button_state(lock)),
        gripper_closed=None if gripper is None or toggle_gripper else bool(m.get_button_state(gripper)),
        gripper_toggle=gripper is not None and toggle_gripper and m.get_button_diff(gripper) == 1,
        home=bool(m.get_button_state(home)),
    )


LAYOUT_FILE = CONFIG_DIR / "layouts" / "ar_control_sm.json"


QUIT_BUTTON = 8


def parse_mobile_feedback(m: MobileIO) -> PoseInputs:
    """The arm inputs from a Mobile IO sample (the controls of ``LAYOUT_FILE``)."""
    return phone_pose_inputs(m, lock=5, home=1, gripper=7)


def mobile_io_pose_device(m: MobileIO, controller: PoseTeleopController, timeout_ms: float = 100.0) -> MobileIODevice[PoseInputs]:
    """A phone running Mobile IO as ``controller``'s input device.

    Shows ``LAYOUT_FILE`` and reads the AR pose and its buttons with
    :func:`parse_mobile_feedback`. The home button reads "Clear Fault" during
    an overtorque fault, and the quit button ends ``run``. Build the
    controller with ``mapping=device_frame_mapping``.
    """
    device = MobileIODevice(m, LAYOUT_FILE, parse_mobile_feedback, quit_button=QUIT_BUTTON, timeout_ms=timeout_ms)
    show_clear_fault(device, controller)
    return device


if __name__ == "__main__":
    parser = config_arg_parser("Control an arm by moving a phone (Mobile IO AR)", CONFIG_DIR)
    add_config_argument(parser, "config", "Arm config, e.g. A-2580-06G.cfg.yaml")
    args = parser.parse_args()
    cfg = load_config(args.config, CONFIG_DIR)
    lookup = hebi.Lookup()
    sleep(2)

    # Find all hardware before anything starts moving
    arm, gripper = create_arm(cfg, lookup)
    arm_control = PoseTeleopController.from_config(arm, cfg, gripper, mapping=device_frame_mapping)

    m = wait_for_mobile_io(lookup, cfg.families[0])
    run(arm_control, mobile_io_pose_device(m, arm_control))
