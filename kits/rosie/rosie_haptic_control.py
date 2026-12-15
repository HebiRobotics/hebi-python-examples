"""Rosie driven from a HEBI haptic arm instead of a phone.

    python -m kits.rosie.rosie_haptic_control rosie-t.cfg.yaml haptic.cfg.yaml [--workspace workspace_example.yaml]

The handle's position only drives the arm, as in the haptic arm demo
(``kits/haptic/haptic_teleop.py``): with the handle floating, the teleop button
makes the arm follow it (``config/haptic.cfg.yaml`` makes it a toggle: press to
start, press again to stop). The arm holds where it is on startup and only
moves on user input; its buttons are the haptic config's ``buttons``.

The handle's joystick and slider drive the base (``base_axes`` in the haptic
config; see ``config/haptic.cfg.yaml``). They are read on every sample, whether
or not the arm is tracking. The base ramps to a stop when they return to the
middle, and when the haptic stops sending feedback.

The handle moves the arm one-to-one, whatever ``xyz_scale`` the Rosie
config sets for the phone demo; the haptic config can set its own
``xyz_scale`` (a number, or one per axis). The arm follows the handle with
the haptic demo's 0.25 s trajectories, not the config's ``delay_time``.

Without an arm (its modules not found), the haptic drives the base alone.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import hebi
import yaml

from kits.common.config import add_config_argument, add_log_argument, config_arg_parser, find_config, load_config, log_dir
from kits.common.input_device import InputDevice, run
from kits.haptic.haptic_input import HandleAxis
from kits.haptic.haptic_teleop import CONFIG_DIR as HAPTIC_CONFIG_DIR
from kits.haptic.haptic_teleop import create_arm_controller, open_haptic_device
from kits.haptic.sdf import load_workspace

from .rosie_base import CONFIG_DIR, LOG_DIR, chassis_velocity, find_rosie

if TYPE_CHECKING:
    from collections.abc import Sequence

    from hebi.experimental import HapticHandleState

    from kits.arms.pose_teleop import PoseInputs
    from kits.bases.omni_base import ChassisVelocity
    from kits.haptic.haptic_teleop import HapticPoseDevice


# Seconds: the haptic demo's trajectory duration (see kits/haptic/haptic_teleop.py)
HAPTIC_TRAJ_DURATION = 0.25


@dataclass(frozen=True)
class OmniBaseAxes:
    """Which handle axes drive an omni base: ``forward``, ``left`` and ``ccw`` (turn), each optional.

    The config may also set the axes' ``center``, ``span`` (V) and ``deadzone``
    (see :class:`~kits.haptic.haptic_input.HandleAxis`), which apply to every axis.
    """

    forward: HandleAxis | None = None
    left: HandleAxis | None = None
    ccw: HandleAxis | None = None

    @classmethod
    def from_config(cls, axes: dict[str, Any] | None) -> OmniBaseAxes:
        axes = dict(axes or {})
        calibration = {key: float(axes.pop(key)) for key in ("center", "span", "deadzone") if key in axes}
        unknown = set(axes) - {"forward", "left", "ccw"}
        if unknown:
            raise ValueError(f"Unknown base axes in haptic config: {sorted(unknown)}")
        return cls(**{motion: HandleAxis.from_config(cfg, **calibration) for motion, cfg in axes.items()})

    def velocity(self, handle: HapticHandleState) -> ChassisVelocity:
        def read(axis: HandleAxis | None) -> float:
            return 0.0 if axis is None else axis.read(handle)

        return chassis_velocity(read(self.forward), read(self.left), read(self.ccw))


class RosieHapticDevice(InputDevice[tuple]):
    """The haptic arm as Rosie's input device: the handle's axes drive the base, and its pose the arm, if there is one.

    For ``run([base_control])`` or ``run([base_control, arm_control])``: each
    ``poll`` returns one input per controller.
    """

    def __init__(self, pose_device: HapticPoseDevice, axes: OmniBaseAxes):
        self.pose_device = pose_device
        self.axes = axes
        self._with_arm: bool | None = None  # set by attach

    @property
    def quit_requested(self) -> bool:
        return self.pose_device.quit_requested

    def attach(self, controllers: Sequence[Any]):
        """``[base_control]`` or ``[base_control, arm_control]``."""
        if len(controllers) not in (1, 2):
            raise ValueError(f"Expected [base_control] or [base_control, arm_control], got {len(controllers)} controllers")
        self._with_arm = len(controllers) == 2
        if self._with_arm:
            self.pose_device.attach(controllers[1])  # force feedback while the arm tracks the handle

    def start(self):
        self.pose_device.start()

    def poll(self) -> tuple[ChassisVelocity, PoseInputs] | tuple[ChassisVelocity] | None:
        if self._with_arm is None:
            raise RuntimeError("attach() the controllers before polling")
        arm_inputs = self.pose_device.poll()
        if arm_inputs is None:
            return None
        base_inputs = self.axes.velocity(self.pose_device.handle)
        return (base_inputs, arm_inputs) if self._with_arm else (base_inputs,)

    def flush(self):
        self.pose_device.flush()

    def close(self):
        self.pose_device.close()


def main(argv: Sequence[str] | None = None):
    parser = config_arg_parser("Rosie: omni base + arm, driven from a HEBI haptic arm", CONFIG_DIR, HAPTIC_CONFIG_DIR)
    add_config_argument(parser, "config", "Rosie config, e.g. rosie-t.cfg.yaml")
    add_config_argument(parser, "haptic", "Haptic config, e.g. haptic.cfg.yaml")
    parser.add_argument("--workspace", help="Arm workspace limits and obstacles, e.g. workspace_example.yaml")
    add_log_argument(parser, LOG_DIR)
    args = parser.parse_args(argv)

    cfg = load_config(args.config, CONFIG_DIR)
    haptic_path = find_config(args.haptic, CONFIG_DIR, HAPTIC_CONFIG_DIR)
    haptic_cfg = yaml.safe_load(haptic_path.read_text()) or {}
    axes = OmniBaseAxes.from_config(haptic_cfg.get("base_axes"))
    limits, obstacles = load_workspace(str(find_config(args.workspace, CONFIG_DIR, HAPTIC_CONFIG_DIR)) if args.workspace else None)
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    pose_device = open_haptic_device(haptic_path, lookup, obstacles)
    # The Rosie config's xyz_scale and delay_time are for the phone, so the haptic's override them
    controllers = find_rosie(
        cfg,
        lookup,
        lambda arm, gripper: create_arm_controller(
            arm,
            cfg,
            gripper,
            workspace_limits=limits,
            xyz_scale=haptic_cfg.get("xyz_scale", 1.0),
            traj_duration=HAPTIC_TRAJ_DURATION,
        ),
    )

    run(controllers, RosieHapticDevice(pose_device, axes), log_dir=log_dir(args, LOG_DIR))


if __name__ == "__main__":
    main()
    sys.exit(0)
