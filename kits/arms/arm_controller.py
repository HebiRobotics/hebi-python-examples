"""Shared pieces for arm controllers built on ``kits.common.state_machine``."""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any, Generic, TypeVar

import hebi
import numpy as np
from hebi.arm import OvertorqueFaultMonitorPlugin

from kits.common.config import required_user_data, user_data
from kits.common.state_machine import (
    CancelGoalFaultState,
    Controller,
    ControllerState,
    DisconnectedState,
    HoldExitState,
    ReadyStartupState,
    wait_for,
)

if TYPE_CHECKING:
    from collections.abc import Sequence

    from hebi.arm import Arm, Gripper
    from numpy.typing import NDArray

    from kits.common.mobile_io import MobileIODevice


CONFIG_DIR = Path(__file__).absolute().parent / "config"


I = TypeVar("I")


@dataclass(kw_only=True)
class ArmInputs:
    """The inputs :class:`ArmController`'s own states read. A demo's input class extends it."""

    home: bool = False
    # Either the wanted gripper state (None leaves it as it is), or one press that toggles it
    gripper_closed: bool | None = None
    gripper_toggle: bool = False
    # Clear an overtorque fault (home clears it too)
    clear_fault: bool = False


class ArmController(Controller["Arm", I], Generic[I]):
    """Base for arm controllers.

    Owns an optional gripper. The gripper is *not* attached with
    ``arm.set_end_effector``: without ``aux`` values in every goal, the arm
    reports each update as failed. Instead:

    * In normal states the gripper command is sent every tick (an update
      handler: not while disconnected, faulted or exiting), with the group's
      usual command lifetime.
    * On disconnect, the gripper group's command lifetime is set to 0
      (persist until the next command) and the command is sent once. Nothing
      more is sent while disconnected, and a held object isn't released when
      the old lifetime would have expired.
    * The first normal tick after recovering restores the lifetime.

    If the arm config declares an ``OvertorqueFaultMonitor`` plugin and a joint
    pushes harder than it allows, the arm holds where it is (LEDs yellow,
    :class:`ArmOvertorqueState`) until a ``clear_fault`` or ``home`` input,
    then goes to ``ready_state``. A controller without a ``ready_state``
    ignores the monitor.

    ``ready_state`` is also where
    :class:`~kits.common.state_machine.ReadyStartupState` and
    :class:`ArmHomingState` go, and what a state resumes into after a
    disconnect or M-stop unless it names its own ``resume_state``.

    The states default to the common ones: start in ``ready_state`` without
    moving, drop the goal on an M-stop, and hold on exit.

    :param home_position: Joint positions :class:`ArmHomingState` moves to
        (``arm_home``), over ``homing_time`` seconds. :func:`homing_config`
        reads both from an arm config.
    """

    def __init__(
        self,
        arm: Arm,
        starting_state: type[ControllerState[Any]] = ReadyStartupState,
        fault_state: type[ControllerState[Any]] = CancelGoalFaultState,
        exit_state: type[ControllerState[Any]] = HoldExitState,
        *,
        home_position: Sequence[float] | NDArray[np.float64],
        homing_time: float = 5.0,
        gripper: Gripper | None = None,
        name: str = "Arm",
        input_timeout: float | None = 1.0,
        ready_state: type[ControllerState[Any]] | None = None,
    ):
        super().__init__(arm, starting_state, fault_state, exit_state, input_timeout=input_timeout, ready_state=ready_state, name=name)
        self.arm_home = np.asarray(home_position, dtype=np.float64)
        self.homing_time = homing_time
        self.gripper = gripper
        # Only if the arm config declares one
        self.overtorque_monitor = arm.get_plugin_by_type(OvertorqueFaultMonitorPlugin)
        self._saved_gripper_lifetime_ms: int | None = None
        self.add_transition_handler(self._set_led_color)
        if gripper is not None:
            self.add_update_handler(self._send_gripper)

    @classmethod
    def from_config(cls, arm: Arm, cfg: hebi.config.HebiConfig, gripper: Gripper | None = None, **kwargs: Any):
        """Read ``home_position`` (required) and homing time from ``cfg.user_data`` (:func:`homing_config`).
        Keyword arguments override."""
        return cls(arm, gripper=gripper, **{**homing_config(cfg), **kwargs})

    @property
    def arm(self) -> Arm:
        return self.manager

    @staticmethod
    def _set_led_color(controller: ArmController[Any], new_state: ControllerState[Any]) -> None:
        """The same arm colors in every demo: blue when disconnected, the state's ``led_color`` otherwise."""
        if isinstance(new_state, DisconnectedState):
            color = "blue"
        else:
            color = getattr(new_state, "led_color", "transparent")
        controller.arm.pending_command.led.color = color

    @property
    def _gripper_group(self):
        # hebi.arm.Gripper has no public accessor for its group.
        return self.gripper._group

    def on_disconnect(self) -> None:
        super().on_disconnect()
        if self.gripper is not None and self._saved_gripper_lifetime_ms is None:
            group = self._gripper_group
            self._saved_gripper_lifetime_ms = group.command_lifetime
            group.command_lifetime = 0
            self.gripper.send()

    def _send_gripper(self, controller, state) -> None:
        # Update handlers don't run while disconnected, faulted or exiting.
        if self._saved_gripper_lifetime_ms is not None:
            self._gripper_group.command_lifetime = self._saved_gripper_lifetime_ms
            self._saved_gripper_lifetime_ms = None
        self.gripper.send()

    def set_gripper(self, closed: bool | None) -> None:
        """Open or close the gripper. ``None`` leaves it as it is."""
        if self.gripper is None or closed is None:
            return
        is_closed = self.gripper.state == 1.0
        if closed and not is_closed:
            print(f"{self.prefix}Gripper close")
            self.gripper.close()
        elif not closed and is_closed:
            print(f"{self.prefix}Gripper open")
            self.gripper.open()

    def toggle_gripper(self) -> None:
        if self.gripper is None:
            return
        self.set_gripper(self.gripper.state != 1.0)

    def apply_gripper(self, inputs: ArmInputs) -> None:
        """Apply an input's ``gripper_toggle`` (one press) if set, else its ``gripper_closed``."""
        if inputs.gripper_toggle:
            self.toggle_gripper()
        else:
            self.set_gripper(inputs.gripper_closed)

    def pre_update(self, t_now):
        if (
            self.ready_state is not None
            and self.overtorque_monitor is not None
            and self.overtorque_monitor.is_faulted()
            and not isinstance(self.state, ArmOvertorqueState)
        ):
            return ArmOvertorqueState(self)
        return None

    def hold_measured_position(self, ramp_time: float = 0.5):
        """Hold where the arm *is*, not where it was commanded (after an overtorque they differ)."""
        goal = hebi.arm.Goal(self.arm.size)
        goal.add_waypoint(t=ramp_time, position=np.array(self.arm.last_feedback.position, dtype=np.float64))
        self.arm.set_goal(goal)

    def move_to(self, position: Sequence[float] | NDArray[np.float64], duration: float) -> None:
        """Joint-space move to ``position`` over ``duration`` seconds."""
        goal = hebi.arm.Goal(self.arm.size)
        goal.add_waypoint(t=duration, position=position)
        self.arm.set_goal(goal)

    def current_position(self) -> NDArray[np.float64]:
        """Commanded position if the modules report one, else measured position (a copy)."""
        pos = self.arm.last_feedback.position_command
        if np.any(np.isnan(pos)):
            pos = self.arm.last_feedback.position
        return np.array(pos, dtype=np.float64)


@dataclass(eq=False)
class ArmHomingState(ControllerState[ArmController[Any]]):
    """Moves to the controller's ``arm_home`` over its ``homing_time``, then goes to its ``ready_state``."""

    led_color = "magenta"

    def on_enter(self, from_state, **kwargs):
        self.controller.move_to(self.controller.arm_home, self.controller.homing_time)

    def update(self, t_now, **kwargs):
        if self.controller.arm.at_goal:
            return self.controller.ready_state(self.controller)
        return None

    def receive_inputs(self, t_now, inputs: ArmInputs, **kwargs):
        self.controller.apply_gripper(inputs)


@dataclass(eq=False)
class ArmOvertorqueState(ControllerState[ArmController[Any]]):
    """A joint pushed harder than the arm's ``OvertorqueFaultMonitor`` allows: hold where the arm is until cleared.

    A ``clear_fault`` or ``home`` input clears it, into the controller's ``ready_state``.
    """

    led_color = "yellow"

    def on_enter(self, from_state, **kwargs):
        joint, torque = self.controller.overtorque_monitor.faulted_joint_and_torque()
        print(f"{self.controller.prefix}Torque error limit exceeded on joint {joint}: {torque:.1f} Nm. Press home to clear.")
        self.controller.hold_measured_position()

    def receive_inputs(self, t_now, inputs: ArmInputs, **kwargs):
        self.controller.apply_gripper(inputs)  # e.g. let go of what's stuck
        if inputs.clear_fault or inputs.home:
            self.request(self.controller.ready_state(self.controller))

    def update(self, t_now, **kwargs):
        if (ready := self.take_request()) is not None:
            print(f"{self.controller.prefix}Torque fault cleared")
            self.controller.overtorque_monitor.reset()
        return ready

    def resume_state(self):
        # Still faulted after a disconnect or M-stop
        return ArmOvertorqueState(self.controller)


HOME_LABEL = '⟲'
CLEAR_FAULT_LABEL = 'Clear\nFault'


def show_clear_fault(device: MobileIODevice, controller: ArmController, button: int = 1):
    """Relabel the Mobile IO home ``button`` "Clear Fault" while ``controller`` is in an overtorque fault,
    since pressing it then only clears the fault (see ``ArmOvertorqueState``). Call before the controller starts.
    """
    shown = HOME_LABEL  # control thread only

    def on_transition(controller, new_state):
        nonlocal shown
        label = CLEAR_FAULT_LABEL if isinstance(new_state, ArmOvertorqueState) else HOME_LABEL
        if label != shown:
            shown = label
            device.set_button_label(button, label)

    controller.add_transition_handler(on_transition)


def homing_config(cfg: hebi.config.HebiConfig) -> dict[str, Any]:
    """``home_position`` (required) and ``homing_time`` from an arm config's ``user_data``, as controller arguments.

    ``homing_duration`` is accepted for ``homing_time``; the default is 5 s.
    """
    return {
        "home_position": required_user_data(cfg, "home_position"),
        "homing_time": float(user_data(cfg, "homing_time", "homing_duration", default=5.0)),
    }


def create_arm(cfg: hebi.config.HebiConfig, lookup: hebi.Lookup, *, with_gripper: bool = True) -> tuple[Arm, Gripper | None]:
    """Find the arm in ``cfg`` (raises if missing) and, unless ``with_gripper`` is false, the gripper it declares
    (:func:`find_gripper`). Starts nothing."""
    arm = hebi.arm.create_from_config(cfg, lookup)
    return arm, find_gripper(lookup, cfg) if with_gripper else None


def find_gripper(lookup: hebi.Lookup, cfg: hebi.config.HebiConfig, attempts: int = 3) -> Gripper | None:
    """Find the gripper an arm config declares, or ``None`` if it declares none or it isn't found.

    Reads the convention of the ``*G`` arm configs: ``has_gripper: true`` in
    ``user_data`` and gripper gains as ``gains: gripper:``. Also accepts
    ``gripper_name`` / ``gripper_family`` / ``gripper_gains`` in ``user_data``
    (as in ``ex_AR_kit_w_gripper.cfg.yaml``). Efforts come from
    ``gripper_close_effort`` / ``gripper_open_effort``. Not finding a declared
    gripper after ``attempts`` tries is a warning, so a demo can run without it.
    """
    name = user_data(cfg, "gripper_name")
    if name is None:
        if not user_data(cfg, "has_gripper", default=False):
            return None
        name = "gripperSpool"
    family = user_data(cfg, "gripper_family", default=cfg.families[0])

    group = wait_for(lambda: lookup.get_group_from_names([family], [name]), f"gripper module {family}/{name}", attempts=attempts)
    if group is None:
        print(f"WARNING: gripper {family}/{name} not found, continuing without it")
        return None

    gripper = hebi.arm.Gripper(
        group,
        float(user_data(cfg, "gripper_close_effort", default=-5.0)),
        float(user_data(cfg, "gripper_open_effort", default=1.0)),
    )
    gains = user_data(cfg, "gripper_gains", default=(cfg.gains or {}).get("gripper"))
    if gains is not None:
        gripper.load_gains(os.path.join(cfg.config_location, gains))
    gripper.open()
    return gripper
