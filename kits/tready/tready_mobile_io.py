from __future__ import annotations

from collections.abc import Sequence
from enum import Enum, auto
from time import time
from typing import TYPE_CHECKING

import numpy as np

from kits.common.mobile_io import MobileIODevice
from kits.tready.treaded_base import (
    TreadyAligningState,
    TreadyCompliantFlippersState,
    TreadyDeployingState,
    TreadyFlatteningState,
    TreadyHomingState,
    TreadyRearingState,
    TreadyStartupState,
    TreadyTeleopState,
)
from kits.tready.treaded_base_core import (
    ChassisVelocity,
    TreadyEStopState,
    TreadyInputs,
)

if TYPE_CHECKING:
    from collections.abc import Mapping
    from typing import Any

    from hebi._internal.mobile_io import MobileIO

    from kits.common.mobile_io import LayoutConfig
    from kits.common.state_machine import Controller, ControllerState

    from .treaded_base_core import TreadedBaseController


class MobileIOModes(Enum):
    """Layouts that only a ``LayoutConfig.switch`` changes to, not a controller state."""

    ARM = auto()


class TreadyMobileIO(MobileIODevice[tuple]):
    """The :class:`~kits.common.mobile_io.MobileIODevice` for a Tready demo.

    Run it with the demo's controllers, the base first:
    ``run([base_control, ...], device)``. Each parser returns a tuple with one
    input (or ``None``) per controller. On top of the common device, it shows
    the battery voltage and the base's state (the "Base" status line) as the
    status text and LED, and the torque mode's slider labels. A payload's
    handlers show its state with ``set_status(msg, color, line="Payload")``.

    :param demo_config: Maps a state class (shown when entering that state) or a ``MobileIOModes`` member (shown when a
        layout config's ``switch`` returns it) to a ``LayoutConfig``, or to its ``(layout, parser)``. A layout of ``None``
        keeps the current UI and only switches the parser.
    :param other_idle_inputs: One entry for each controller after the base: inputs that cause no motion or other change,
        sent while the parser mustn't run.

    The other options are the common device's.
    """

    CHARGE_NOW_VOLTAGE = 31.0  # [V]
    LOW_BATTERY_VOLTAGE = 32.0  # [V]

    def __init__(
        self,
        mobile_io: MobileIO,
        demo_config: Mapping[type[ControllerState] | MobileIOModes, LayoutConfig | tuple],
        *,
        quit_button: int,
        other_idle_inputs: tuple = (),
        alternates: Mapping[type[ControllerState], tuple] | None = None,
        timeout_ms: float = 100.0,
    ):
        super().__init__(mobile_io, demo_config, quit_button=quit_button, alternates=alternates, timeout_ms=timeout_ms)
        self.other_idle_inputs = tuple(other_idle_inputs)
        self._status_lines.update(Base="", Payload="")  # in this order, below the battery
        # Shared between threads: guard with _lock
        self.voltage = 0.0
        self.voltage_update_time = 0.0
        self._last_torque_labels: list[str] | None = None  # control thread only

    def attach(self, controllers: TreadedBaseController | Sequence[Controller[Any, Any]]):
        """Show the base's status and every controller's layouts. Call before ``start()``.

        ``controllers`` is the base controller, or the demo's controllers with the base first.
        """
        base_control, *payloads = controllers if isinstance(controllers, Sequence) else [controllers]
        base_control.add_transition_handler(self.base_transition_handler)
        base_control.add_update_handler(self.update_voltage_reading)
        base_control.add_update_handler(self.update_torque_mode)
        base_control.add_update_handler(self.update_startup_msg_base)
        super().attach(payloads)

    # ------------------------------------------------------------------
    # Control thread: record changes only
    # ------------------------------------------------------------------

    def base_transition_handler(self, controller: TreadedBaseController, new_state: ControllerState):
        self.layout_transition_handler(controller, new_state)
        msg, color = "", None
        match new_state:
            case TreadyDeployingState():
                msg, color = "Robot Deploying\nPlease wait...", "blue"
            case TreadyHomingState():
                msg, color = "Robot Homing Sequence\nPlease wait...", "blue"
            case TreadyAligningState():
                msg, color = "Robot Flippers Centering\nPlease wait...", "blue"
            case TreadyFlatteningState():
                msg, color = "Robot Flippers Flattening\nPlease wait...", "blue"
            case TreadyRearingState():
                msg, color = "Robot Rearing Up\nPlease wait...", "blue"
            case TreadyStartupState() as startup:
                msg, color = self._startup_msg(startup), "yellow" if startup.unlocked_flippers else None
            case TreadyTeleopState():
                msg, color = "Robot Ready to Control", "green"
            case TreadyEStopState():
                msg, color = "Emergency Stop Activated", "red"
        self.set_status(msg, color, line="Base")

    def update_torque_mode(self, controller: TreadedBaseController, state: ControllerState):
        """Queue the torque-mode slider labels while in compliant flipper mode.

        Compares against the labels last queued instead of using
        ``state.torque_labels_changed``: that flag is set per input on the main
        thread, so two inputs between control ticks would hide a change.
        """
        if not isinstance(state, TreadyCompliantFlippersState):
            self._last_torque_labels = None
            return
        labels = list(state.torque_labels)
        if labels != self._last_torque_labels:
            self._last_torque_labels = labels
            for i, label in enumerate(labels):
                self.set_axis_label(i + 3, label)

    def update_startup_msg_base(self, controller: TreadedBaseController, state: ControllerState):
        if isinstance(state, TreadyStartupState):
            self.set_status(self._startup_msg(state), line="Base")

    def update_voltage_reading(self, controller: TreadedBaseController, state: ControllerState):
        t_now = time()
        if t_now > self.voltage_update_time:
            self.voltage_update_time = t_now + 10.0  # update every 10 seconds
            voltage = float(np.mean(controller.base.last_feedback.voltage))
            with self._lock:
                self.voltage = voltage

    @staticmethod
    def _startup_msg(state: TreadyStartupState) -> str:
        return "     ".join(f"- Flipper {i + 1} is wound \n" for i in state.unlocked_flippers)

    # ------------------------------------------------------------------
    # Main thread
    # ------------------------------------------------------------------

    def _status(self) -> tuple[str, str]:
        text, color = super()._status()
        with self._lock:
            voltage = self.voltage
        # voltage is 0 until the first reading, which isn't a low battery
        if 0 < voltage < self.CHARGE_NOW_VOLTAGE:
            battery = f"CHARGE NOW! {voltage:.2f}V"
        elif 0 < voltage < self.LOW_BATTERY_VOLTAGE:
            battery = f"Low Battery: {voltage:.2f}V"
        else:
            battery = f"Battery: {voltage:.2f}V"
        return f"{battery}\n{text}" if text else battery, color

    def _idle_inputs(self) -> tuple | None:
        # No base input before the first layout is confirmed: it would end startup before the operator has seen anything
        base = None if self.active_key is None else TreadyInputs()
        held = (base, *self.other_idle_inputs)
        return None if all(inputs is None for inputs in held) else held


# ----------------------------------------------------------------------
# Parsers and shared parser pieces (main thread)
# ----------------------------------------------------------------------

TORQUE_MODE_SLIDER_VALUES = [0, -0.5, 1, 1]
FLIPPER_SLIDERS = (3, 4, 5, 6)


def handle_torque_toggle(m: MobileIO, torque_btn: int):
    """Free the flipper sliders when torque mode turns on.

    Call on every sample, before any early return, so a toggle is never missed. Not acknowledged: waiting here would
    stall the input loop, and a lost send leaves a slider in the wrong mode. Leaving torque mode needs nothing: the base
    re-enters Teleop, which sends the layout again with its snaps and labels.
    """
    if m.get_button_diff(torque_btn) == 1:
        for axis, value in zip(FLIPPER_SLIDERS, TORQUE_MODE_SLIDER_VALUES, strict=True):
            m.set_snap(axis, np.nan, blocking=False)
            m.set_axis_value(axis, value, blocking=False)


def parse_flippers(m: MobileIO, height_up_btn: int, height_down_btn: int, sliders=FLIPPER_SLIDERS) -> list[float]:
    """Flipper velocity commands: the height buttons move all four, otherwise one slider per flipper.

    ``sliders`` has one axis per flipper (FL, FR, BL, BR); repeat an axis to
    drive two flippers from one slider.
    """
    height = m.get_button_state(height_up_btn) - m.get_button_state(height_down_btn)
    if height != 0:
        return [-height / 2] * 4
    return [m.get_axis_state(axis) for axis in sliders]


def torque_inputs(m: MobileIO, torque_btn: int) -> dict[str, bool]:
    """The ``torque_mode`` / ``torque_toggle`` fields of ``TreadyInputs``."""
    return {
        "torque_mode": bool(m.get_button_state(torque_btn)),
        "torque_toggle": m.get_button_diff(torque_btn) != 0,
    }


def update_startup_mode(m: MobileIO):
    # Startup buttons, joysticks, and sliders
    mapping = {
        "override_base_btn": 1,
        "unlock_flippers_btn": 3,
    }

    override_startup = m.get_button_state(mapping["override_base_btn"])

    return (TreadyInputs(override_startup=override_startup),)


def update_drive_mode(m: MobileIO, rear_up_btn: int | None = 3, flatten_btn: int | None = 4):
    """Parse the standard drive layout.

    Layouts that use buttons 3/4 for something else pass ``None`` for ``rear_up_btn``/``flatten_btn``.
    """
    mapping = {
        "reset_pose_btn": 1,
        "torque_btn": 2,
        "rear_up_btn": rear_up_btn,
        "flatten_btn": flatten_btn,
        "height_up_btn": 5,
        "recenter_btn": 6,
        "height_down_btn": 7,
        "turn_joy": 1,
        "forward_joy": 2,
    }

    handle_torque_toggle(m, mapping["torque_btn"])
    torque = torque_inputs(m, mapping["torque_btn"])

    if m.get_button_state(mapping["reset_pose_btn"]):
        return (TreadyInputs(home=True, **torque),)
    if m.get_button_state(mapping["recenter_btn"]):
        return (TreadyInputs(align_flippers=True, **torque),)
    if mapping["rear_up_btn"] is not None and m.get_button_state(mapping["rear_up_btn"]):
        return (TreadyInputs(rear_up=True, **torque),)
    if mapping["flatten_btn"] is not None and m.get_button_state(mapping["flatten_btn"]):
        return (TreadyInputs(flatten_flippers=True, **torque),)

    return (
        TreadyInputs(
            base_motion=ChassisVelocity(
                m.get_axis_state(mapping["forward_joy"]),
                m.get_axis_state(mapping["turn_joy"]),
            ),
            flippers=parse_flippers(m, mapping["height_up_btn"], mapping["height_down_btn"]),
            **torque,
        ),
    )
