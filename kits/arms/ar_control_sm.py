"""Control an arm by moving a phone running Mobile IO (AR tracking).

The state machine is shared with the haptic arm demo (``pose_teleop.py``):
the arm holds where it is on startup and only moves on user input. Unlock
(lock button) to start tracking the phone; lock again to stop.

    python -m kits.arms.ar_control_sm A-2580-06G.cfg.yaml

runs ``kits/arms/pose_teleop_demo.py``, the entry point for every pose
device: the same as ``python -m kits.arms.pose_teleop_demo A-2580-06G.cfg.yaml``.
This module holds the phone's part, :func:`mobile_io_pose_device`.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from kits.common.mobile_io import MobileIODevice
from kits.common.utils import rotation_from_wxyz

from .arm_controller import CONFIG_DIR, show_clear_fault
from .pose_teleop import PoseInputs

if TYPE_CHECKING:
    from hebi._internal.mobile_io import MobileIO
    from numpy.typing import NDArray

    from .pose_teleop import PoseTeleopController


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
    # The single pose teleop entry point, which uses the phone unless given --haptic
    from kits.arms.pose_teleop_demo import main

    main()
