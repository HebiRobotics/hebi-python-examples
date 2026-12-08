"""Tready base plus a MAPS input arm driving a follower arm with a gripper.

    python -m kits.tready.tready_leader_follower_control tready.cfg.yaml maps-input-arm.cfg.yaml tready-maps-follower-arm.cfg.yaml

The base's Mobile IO drives the base. A second Mobile IO, in the follower arm's
family (or the arm config's ``mobile_io_family``, if it has one), runs the arm: "Follow" makes the follower's end
effector copy the MAPS arm's motion from that moment (``base_frame_mapping``),
"Grip" closes the gripper, and the home button homes the arm. The MAPS arm and
the follower don't need to be aligned first: only the MAPS arm's motion since
"Follow" was turned on counts.
"""

from __future__ import annotations

from pathlib import Path
from time import monotonic
from typing import TYPE_CHECKING

import hebi
import numpy as np

from kits.arms.arm_controller import ArmHomingState, ArmOvertorqueState, find_gripper, show_clear_fault
from kits.arms.pose_teleop import PoseIdleState, PoseInputs, PoseTeleopController, PoseTeleopState, base_frame_mapping
from kits.common.config import required_user_data, user_data
from kits.common.gains import load_gains
from kits.common.input_device import DeviceGroup, run
from kits.common.mobile_io import MobileIODevice, wait_for_mobile_io
from kits.common.state_machine import wait_for_group

from .demo_runner import LAYOUT_DIR, create_base_controller, drive_mobile_io, load_config, log_dir, parse_args

if TYPE_CHECKING:
    from collections.abc import Callable

    from hebi._internal.mobile_io import MobileIO
    from numpy.typing import NDArray

# Arm Mobile IO: config/layouts/TreadwardMAPSArmController.json
ARM_LAYOUT = LAYOUT_DIR / "TreadwardMAPSArmController.json"
HOME_BTN = 1
FOLLOW_BTN = 2
GRIP_BTN = 3
QUIT_BTN = 8


class MapsArm:
    """The MAPS input arm's end-effector pose, from its latest feedback."""

    # Older feedback than this means the MAPS arm is gone
    STALE_S = 0.25

    def __init__(self, group: hebi.Group, hrdf: str | Path):
        self.group = group
        self.model = hebi.robot_model.import_from_hrdf(str(hrdf))
        self._position: NDArray[np.float64] | None = None
        self._received = 0.0
        group.feedback_frequency = 200.0
        group.add_feedback_handler(self._on_feedback)

    def _on_feedback(self, fbk: hebi.GroupFeedback):
        # Group feedback thread: swap in a new array (atomic) rather than write into the old one
        self._position = np.array(fbk.position, dtype=np.float64)
        self._received = monotonic()

    def pose(self) -> tuple[NDArray[np.float64], NDArray[np.float64]] | None:
        """``(xyz, rot)`` of the MAPS end effector, or ``None`` without recent feedback."""
        position = self._position
        if position is None or monotonic() - self._received > self.STALE_S:
            return None
        frame = self.model.get_end_effector(position)
        return frame[:3, 3], frame[:3, :3]


def maps_parser(maps: MapsArm) -> Callable[[MobileIO], PoseInputs]:
    """A parser for the arm's Mobile IO, with the MAPS arm as the pose. Without MAPS feedback the arm doesn't follow."""

    def parse(m: MobileIO) -> PoseInputs:
        inputs = PoseInputs.idle()
        if (pose := maps.pose()) is not None:
            inputs.xyz, inputs.rot = pose
            inputs.active = m.get_button_state(FOLLOW_BTN) == 1
        inputs.gripper_closed = m.get_button_state(GRIP_BTN) == 1
        inputs.home = bool(m.get_button_state(HOME_BTN))
        return inputs

    return parse


def arm_mobile_io(m: MobileIO, arm_control: PoseTeleopController, maps: MapsArm) -> MobileIODevice[PoseInputs]:
    """The arm's Mobile IO, showing the arm's state. Doesn't wait for samples: the base's Mobile IO paces the loop."""
    device = MobileIODevice(m, ARM_LAYOUT, maps_parser(maps), quit_button=QUIT_BTN, timeout_ms=0.0)

    def show_arm_status(controller, new_state):
        match new_state:
            case ArmHomingState():
                device.set_status("Homing...", "blue")
            case PoseIdleState():
                device.set_status("Ready: turn on Follow to follow the MAPS arm", "blue")
            case PoseTeleopState():
                device.set_status("Following the MAPS arm", "green")
            case ArmOvertorqueState():
                device.set_status("Torque limit exceeded\nPress Clear Fault", "yellow")

    arm_control.add_transition_handler(show_arm_status)
    show_clear_fault(device, arm_control, HOME_BTN)
    return device


def arm_mobile_io_family(cfg: hebi.config.HebiConfig) -> str:
    """The arm Mobile IO's family: the follower arm's, unless its config's ``mobile_io_family`` says otherwise."""
    return user_data(cfg, "mobile_io_family", default=cfg.families[0])


def find_follower_arm(cfg: hebi.config.HebiConfig, lookup: hebi.Lookup) -> hebi.arm.Arm:
    """Follower arm from its config, with its gains and plugins.

    The config's ``DoubledJoint`` plugin drives the second shoulder module, but hebi-py doesn't send that
    module any gains, so this sends it the config's ``mirror_gains``.
    """
    arm = hebi.arm.create_from_config(cfg, lookup)
    mirror = next(p for p in cfg.plugins or () if p["type"] == "DoubledJoint")
    mirror_group = wait_for_group(lookup, mirror["group_family"], mirror["group_name"])
    load_gains(mirror_group, Path(cfg.config_location) / required_user_data(cfg, "mirror_gains"))
    return arm


if __name__ == "__main__":
    args = parse_args(
        "Tready base with a MAPS-driven follower arm and gripper",
        maps_config="MAPS input device config, e.g. maps-input-arm.cfg.yaml",
        follower_arm_config="Follower arm config, e.g. tready-maps-follower-arm.cfg.yaml",
    )
    cfg = load_config(args.base_config)
    maps_cfg = load_config(args.maps_config)
    follower_cfg = load_config(args.follower_arm_config)
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    m_base = wait_for_mobile_io(lookup, cfg.families[0])
    base_control = create_base_controller(cfg, lookup)
    m_arm = wait_for_mobile_io(lookup, arm_mobile_io_family(follower_cfg))
    maps = MapsArm(wait_for_group(lookup, maps_cfg.families, maps_cfg.names), maps_cfg.hrdf)
    if (gripper := find_gripper(lookup, follower_cfg)) is None:
        raise RuntimeError("This demo needs the follower arm's gripper")
    arm_control = PoseTeleopController.from_config(
        find_follower_arm(follower_cfg, lookup), follower_cfg, gripper, mapping=base_frame_mapping, name="Arm"
    )

    # The base's device returns a 1-tuple, as for run([base_control], ...); the arm's returns one input
    device = DeviceGroup((drive_mobile_io(m_base), 1), arm_mobile_io(m_arm, arm_control, maps))

    run([base_control, arm_control], device, log_dir=log_dir(args))
