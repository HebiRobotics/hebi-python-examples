"""Teleoperate an arm's end effector from a device that reports a 6-DoF pose.

Used by the Mobile IO AR demo (``ar_control_sm.py``, phone pose) and the haptic
arm demo (``kits/haptic/haptic_teleop.py``, haptic handle pose).

States: Startup -> Idle <-> Teleop, and Homing on the home input. The arm holds
where it is on startup and only moves on user input. The device's ``active``
input turning on in Idle starts tracking, and turning off stops it. Idle only
starts tracking once it has seen ``active`` off, so a button held through
startup, homing or a dropout must be let go and pressed again. Input loss holds
position and resumes in Idle, so tracking always restarts from a fresh
reference.

If the arm config declares an ``OvertorqueFaultMonitor`` plugin and a joint
pushes harder than it allows, the arm holds where it is (LEDs yellow) until a
``clear_fault`` or ``home`` input, then returns to Idle (``ArmOvertorqueState``,
from ``arm_controller.py``).

**Demo playback.** If the arm config's ``user_data`` names a ``playback_file``
(a HEBI waypoint trajectory file, ``.wtf``, see
https://docs.hebi.us/tools.html#waypoint-trajectory-format), turning the
``playback`` input on in Idle moves the arm to the file's first waypoint over
the homing time, then replays the file in a loop until ``playback`` turns off
(back to Idle) or home is pressed.

**Delta since engage.** When tracking starts, the teleop state records an
:class:`EngageReference`: the device pose and the arm's end-effector pose at
that moment. Every input sample is then turned into an end-effector target by
the controller's *mapping*, a plain function::

    def my_mapping(ref: EngageReference, inputs: PoseInputs) -> tuple[xyz, rot]:
        ...

Two mappings are provided, and they are *not* interchangeable. Both apply the
device's motion since engage to the arm's pose at engage, but they express that
motion in different frames:

* :func:`device_frame_mapping` (AR): motion is measured in the device's own
  frame at engage, so "forward" is where the phone pointed when you unlocked.
  Suits devices whose world frame has an arbitrary heading.
* :func:`base_frame_mapping` (haptic): motion is measured in the device's fixed
  base frame. Suits devices mounted in a known orientation.

To try another mapping, write a function like these and pass it as
``mapping=`` to the controller. ``inputs.xyz_scaling`` already includes the
controller's per-axis ``xyz_scale``.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import TYPE_CHECKING, Any

import hebi
import numpy as np

from kits.common.config import user_data
from kits.common.state_machine import ControllerState

from .arm_controller import ArmController, ArmHomingState, ArmInputs

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence
    from typing import TypeAlias

    from hebi.arm import Arm, Gripper
    from numpy.typing import NDArray


@dataclass(kw_only=True)
class PoseInputs(ArmInputs):
    """One sample from a pose device."""

    xyz: NDArray[np.float64]
    rot: NDArray[np.float64]
    # Multiplies the device's translation: a float, or one value per axis. 0 pauses translation.
    xyz_scaling: float | NDArray[np.float64] = 1.0
    # Track the device: the phone's lock button unlocked, the haptic's teleop button held with the handle floating
    active: bool = False
    # Replay the arm's playback file while on (see PosePlaybackState)
    playback: bool = False

    @classmethod
    def idle(cls) -> PoseInputs:
        """Inputs to send while the device is connected but the arm controls mustn't be used.

        The pose is a placeholder, so this must not be ``active``: a tracking arm would follow it.
        """
        return cls(xyz=np.zeros(3), rot=np.eye(3))


@dataclass(frozen=True)
class EngageReference:
    """Device and arm poses at the moment tracking started."""

    device_xyz: NDArray[np.float64]
    device_rot: NDArray[np.float64]
    arm_xyz: NDArray[np.float64]  # end effector, from FK of arm_joints
    arm_rot: NDArray[np.float64]
    arm_joints: NDArray[np.float64]


if TYPE_CHECKING:
    PoseMapping: TypeAlias = Callable[[EngageReference, PoseInputs], tuple["NDArray[np.float64]", "NDArray[np.float64]"]]


def device_frame_mapping(ref: EngageReference, inputs: PoseInputs):
    """Motion since engage, measured in the device's frame at engage (Mobile IO AR)."""
    xyz = ref.arm_xyz + inputs.xyz_scaling * (ref.device_rot.T @ (inputs.xyz - ref.device_xyz))
    rot = ref.device_rot.T @ inputs.rot @ ref.arm_rot
    return xyz, rot


def base_frame_mapping(ref: EngageReference, inputs: PoseInputs):
    """Motion since engage, measured in the device's fixed base frame (haptic arm)."""
    xyz = ref.arm_xyz + inputs.xyz_scaling * (inputs.xyz - ref.device_xyz)
    rot = inputs.rot @ ref.device_rot.T @ ref.arm_rot
    return xyz, rot


@dataclass(eq=False)
class PoseIdleState(ControllerState["PoseTeleopController"]):
    # Tracking starts on active turning on, so not until it has been seen off here
    seen_inactive: bool = field(default=False, init=False)

    def on_enter(self, from_state, **kwargs):
        self.controller.hold_position()

    def receive_inputs(self, t_now, inputs: PoseInputs, **kwargs):
        self.controller.apply_gripper(inputs)
        if self.has_request:
            return

        if not inputs.active:
            self.seen_inactive = True
        if inputs.home:
            self.request(ArmHomingState(self.controller))
        elif inputs.active and self.seen_inactive:
            teleop = PoseTeleopState(self.controller)
            teleop.set_reference(inputs, self.controller.current_position())
            self.request(teleop)
        elif inputs.playback and self.controller.playback_goal is not None:
            self.request(PosePlaybackState(self.controller))


@dataclass(eq=False)
class PosePlaybackState(ControllerState["PoseTeleopController"]):
    """Replay the controller's ``playback_goal`` in a loop while the ``playback`` input is on."""

    led_color = "cyan"

    def on_enter(self, from_state, **kwargs):
        # Approach the first waypoint over the homing time: the file's own first segment
        # may be short, and the arm could be anywhere.
        start = self.controller.playback_start
        if start is None:  # the first waypoint has no position: start the file from here
            self.controller.arm.set_goal(self.controller.playback_goal)
        else:
            self.controller.move_to(start, self.controller.homing_time)

    def receive_inputs(self, t_now, inputs: PoseInputs, **kwargs):
        self.controller.apply_gripper(inputs)
        if inputs.home:
            self.request(ArmHomingState(self.controller))
        elif not inputs.playback:
            self.request(PoseIdleState(self.controller))

    def update(self, t_now, **kwargs):
        if (requested := self.take_request()) is not None:
            return requested
        if self.controller.arm.at_goal:
            self.controller.arm.set_goal(self.controller.playback_goal)  # again from the top
        return None


@dataclass(eq=False)
class PoseTeleopState(ControllerState["PoseTeleopController"]):
    ref: EngageReference = field(init=False)

    def set_reference(self, inputs: PoseInputs, arm_position: NDArray[np.float64]):
        arm_xyz = np.empty(3)
        arm_rot = np.empty((3, 3))
        self.controller.arm.FK(arm_position, xyz_out=arm_xyz, orientation_out=arm_rot)
        self.ref = EngageReference(
            device_xyz=np.array(inputs.xyz, dtype=np.float64),
            device_rot=np.array(inputs.rot, dtype=np.float64),
            arm_xyz=arm_xyz,
            arm_rot=arm_rot,
            arm_joints=np.array(arm_position, dtype=np.float64),
        )

    def receive_inputs(self, t_now, inputs: PoseInputs, **kwargs):
        self.controller.apply_gripper(inputs)
        if self.has_request:
            return

        if inputs.home:
            self.request(ArmHomingState(self.controller))
        elif not inputs.active:
            self.request(PoseIdleState(self.controller))
        elif (joint_target := self.compute_target(inputs)) is not None:
            self.controller.move_to(joint_target, self.controller.traj_duration)

    def compute_target(self, inputs: PoseInputs) -> NDArray[np.float64] | None:
        controller = self.controller
        if np.any(np.isnan(inputs.xyz)) or np.any(np.isnan(inputs.rot)):
            print(f"{controller.prefix}NaN in device pose, skipping sample")
            return None

        scaled = replace(inputs, xyz_scaling=inputs.xyz_scaling * controller.xyz_scale)
        xyz_target, rot_target = controller.mapping(self.ref, scaled)
        xyz_target = controller.adjust_target(xyz_target)

        # With scaling at 0, keep re-zeroing the device reference so the arm doesn't
        # jump to an accumulated offset when scaling is turned back up.
        if np.all(np.asarray(inputs.xyz_scaling) == 0.0):
            self.ref = replace(self.ref, device_xyz=np.array(inputs.xyz, dtype=np.float64))

        try:
            return controller.arm.ik_target_xyz_so3(controller.ik_seed(self.ref), xyz_target, rot_target)
        except Exception as e:  # noqa: BLE001 - skip one bad IK sample rather than end the demo
            print(f"{controller.prefix}IK failed ({e}) for xyz={xyz_target}, skipping sample")
            return None


class PoseTeleopController(ArmController[PoseInputs]):
    """Arm whose end effector follows a pose device. Homes to a joint-space ``home_position``.

    :param mapping: Turns the device's motion since engage into an end-effector
        target. See the module docstring.
    """

    def __init__(
        self,
        arm: Arm,
        home_position: Sequence[float] | NDArray[np.float64],
        gripper: Gripper | None = None,
        *,
        mapping: PoseMapping,
        homing_time: float = 5.0,
        traj_duration: float = 1.0,
        xyz_scale: Sequence[float] | NDArray[np.float64] | None = None,
        playback_goal: hebi.arm.Goal | None = None,
        name: str = "Arm",
        input_timeout: float | None = 1.0,
    ):
        super().__init__(
            arm,
            home_position=home_position,
            homing_time=homing_time,
            gripper=gripper,
            name=name,
            input_timeout=input_timeout,
            ready_state=PoseIdleState,
        )
        self.mapping = mapping
        self.traj_duration = traj_duration
        self.xyz_scale = np.ones(3) if xyz_scale is None else np.asarray(xyz_scale, dtype=np.float64)
        self.playback_goal = playback_goal
        self.playback_start = None if playback_goal is None else _first_position(playback_goal)

    @classmethod
    def from_config(cls, arm: Arm, cfg: hebi.config.HebiConfig, gripper: Gripper | None = None, **kwargs: Any):
        """Read ``home_position`` (required) and homing time (:func:`~kits.arms.arm_controller.homing_config`),
        trajectory duration, ``xyz_scale`` and ``playback_file`` (see :func:`load_playback_goal`) from ``cfg.user_data``.

        Accepts the key spellings used in the kit configs
        (``homing_duration``/``homing_time``, ``trajectory_duration``/``teleop_trajectory_duration``/``delay_time``).
        Keyword arguments override the config.
        """
        params = {
            "traj_duration": float(user_data(cfg, "trajectory_duration", "teleop_trajectory_duration", "delay_time", default=1.0)),
            "xyz_scale": user_data(cfg, "xyz_scale", default=None),
            "playback_goal": load_playback_goal(cfg, arm.size),
        }
        return super().from_config(arm, cfg, gripper, **{**params, **kwargs})

    # Hooks for controllers that need more than a mapping function

    def adjust_target(self, xyz: NDArray[np.float64]) -> NDArray[np.float64]:
        """Change the mapped end-effector position before IK (e.g. to keep it in a workspace). Unchanged by default."""
        return xyz

    def ik_seed(self, ref: EngageReference) -> NDArray[np.float64]:
        """Joint positions to start IK from. Default: the arm's joints at engage."""
        return ref.arm_joints


def load_playback_goal(cfg: hebi.config.HebiConfig, dof: int) -> hebi.arm.Goal | None:
    """The waypoint trajectory file (``.wtf``) named by ``user_data: playback_file``, or None if there isn't one.

    A relative path is relative to the arm config's folder.
    """
    name = user_data(cfg, "playback_file")
    if name is None:
        return None
    path = Path(name)
    if not path.is_absolute():
        path = Path(cfg.config_location) / path
    goal = hebi.arm.Goal.import_from_file(path)
    if goal.dof_count != dof:
        raise ValueError(f"Playback file {path} has {goal.dof_count} joints, the arm has {dof}")
    return goal


def _first_position(goal: hebi.arm.Goal) -> NDArray[np.float64] | None:
    """The goal's first waypoint position, or None if any joint of it is unset (NaN)."""
    n = goal.waypoint_count
    positions = np.empty((goal.dof_count, n))
    goal.get_waypoints(times=np.empty(n), positions=positions)
    first = positions[:, 0].copy()
    return None if np.any(np.isnan(first)) else first
