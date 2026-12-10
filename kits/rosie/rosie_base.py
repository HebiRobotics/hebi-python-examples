"""Rosie's omni base and the setup every Rosie demo shares, whatever drives it (a phone, a haptic arm).

The demos are ``rosie_arm_io_control.py`` (Mobile IO) and ``rosie_haptic_control.py`` (HEBI haptic arm).
"""

from __future__ import annotations

import time
import typing
import warnings
from dataclasses import dataclass
from pathlib import Path

from kits.common.state_machine import Controller, ControllerState, wait_for

from ..bases.omni_base import ChassisVelocity, OmniBase
from .rosie_utils import setup_arm, setup_base

if typing.TYPE_CHECKING:
    from collections.abc import Callable

    import hebi
    from hebi.arm import Arm, Gripper
    from hebi.config import HebiConfig

    from kits.arms.pose_teleop import PoseTeleopController

CONFIG_DIR = Path(__file__).parent / "config"
LOG_DIR = Path(__file__).parent / "logs"


def chassis_velocity(forward: float, left: float, ccw: float) -> ChassisVelocity:
    """The base velocity for stick deflections in [-1, 1]: cubed for fine control near the middle, at most 1 m/s and 2 rad/s."""
    return ChassisVelocity(pow(forward, 3), pow(left, 3), pow(ccw, 3) * 2)


@dataclass(eq=False)
class RosieDriveState(ControllerState["RosieBaseController"]):
    """Drives the base from the input device: each sample ramps it to that velocity, and back to a stop if no more come."""

    def receive_inputs(self, t_now, inputs: ChassisVelocity, **kwargs):
        self.controller.base.build_smooth_velocity_trajectory(inputs.x, inputs.y, inputs.rz, t_now)


@dataclass(eq=False)
class RosieBaseFaultState(ControllerState["RosieBaseController"]):
    """M-stop: drop the trajectory, so nothing is driven to on release. Driving resumes once it's released."""

    def on_enter(self, from_state, **kwargs):
        self.controller.base.clear_motion()


@dataclass(eq=False)
class RosieBaseExitState(ControllerState["RosieBaseController"]):
    """Stop the wheels. ``Controller.stop`` then stops the base's thread, which commands them to stop once more."""

    def on_enter(self, from_state, **kwargs):
        self.controller.base.clear_motion()


class RosieBaseController(Controller["OmniBase", ChassisVelocity]):
    """Rosie's omni base on its own thread, driven by ``ChassisVelocity`` samples.

    Nothing moves until the first sample. Without samples for ``input_timeout`` the base ramps to a stop.
    """

    def __init__(self, base: OmniBase, *, input_timeout: float | None = 1.0):
        super().__init__(base, RosieDriveState, RosieBaseFaultState, RosieBaseExitState, input_timeout=input_timeout, name="Base")

    @property
    def base(self) -> OmniBase:
        return self.manager

    def on_disconnect(self):
        # A wheel position hold would fight anyone pushing the base: ramp the chassis to a stop instead
        self.base.build_smooth_velocity_trajectory(0.0, 0.0, 0.0, time.time())


def find_rosie(
    cfg: HebiConfig, lookup: hebi.Lookup, make_arm_control: Callable[[Arm, Gripper | None], PoseTeleopController]
) -> list[Controller]:
    """Find Rosie's base and arm, and build their controllers: ``[base]``, or ``[base, arm]`` if the arm is found.

    ``make_arm_control(arm, gripper)`` builds the arm's controller, which is what differs between the input devices.
    Without the arm (its modules not found), Rosie drives the base alone. Starts nothing.
    """
    base_control = RosieBaseController(setup_base(lookup, cfg.families[0]))
    arm, gripper = setup_arm(cfg, lookup)
    if arm is None:
        warnings.warn("Could not find arm! Continuing without...", stacklevel=2)
        return [base_control]
    wait_for(lambda: arm.update() or None, "feedback from the arm")
    return [base_control, make_arm_control(arm, gripper)]
