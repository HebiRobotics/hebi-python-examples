from __future__ import annotations

from enum import Enum, auto
from time import time
from typing import TYPE_CHECKING

import numpy as np

from kits.common.input_device import as_controller_list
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
    from collections.abc import Callable, Mapping, Sequence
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
        layout config's ``switch`` returns it) to a ``LayoutConfig``.
    :param other_idle_inputs: One entry for each controller after the base: inputs that cause no motion or other change.
        With an idle ``TreadyInputs()`` for the base, they are the device's ``idle_inputs``.
    :param options: The common device's other options; ``quit_button`` is required.
    """

    CHARGE_NOW_VOLTAGE = 31.0  # [V]
    LOW_BATTERY_VOLTAGE = 32.0  # [V]

    def __init__(
        self,
        mobile_io: MobileIO,
        demo_config: Mapping[type[ControllerState] | MobileIOModes, LayoutConfig],
        *,
        other_idle_inputs: tuple = (),
        **options: Any,
    ):
        super().__init__(mobile_io, demo_config, idle_inputs=(TreadyInputs(), *other_idle_inputs), **options)
        self._status_lines.update(Base="", Payload="")  # in this order, below the battery
        # Shared between threads: guard with _lock
        self.voltage = 0.0
        self.voltage_update_time = 0.0
        self._last_torque_labels: list[str] | None = None  # control thread only

    def attach(self, controllers: TreadedBaseController | Sequence[Controller[Any, Any]]):
        """Show the base's status and every controller's layouts. Call before ``start()``.

        ``controllers`` is the base controller, or the demo's controllers with the base first.
        """
        base_control, *payloads = as_controller_list(controllers)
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
        """Queue the torque-mode slider labels while in compliant flipper mode, when they differ from those last queued.

        Compared here, on the control thread, so a change is never missed however many inputs arrive between ticks.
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


# ----------------------------------------------------------------------
# Parsers and shared parser pieces (main thread)
# ----------------------------------------------------------------------

TORQUE_MODE_SLIDER_VALUES = [0, -0.5, 1, 1]
FLIPPER_SLIDERS = (3, 4, 5, 6)

# The base controls every Tready drive layout has
RESET_BTN, TORQUE_BTN, HEIGHT_UP_BTN, RECENTER_BTN, HEIGHT_DOWN_BTN = 1, 2, 5, 6, 7
TURN_AXIS, FORWARD_AXIS = 1, 2
# What buttons 3 and 4 do on the standard drive layout: the TreadyInputs flag each sets while held
DRIVE_ACTIONS: Mapping[int, str] = {3: "rear_up", 4: "flatten_flippers"}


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
    """The ``torque_mode`` field of ``TreadyInputs``."""
    return {"torque_mode": bool(m.get_button_state(torque_btn))}


def startup_inputs(m: MobileIO, override_btn: int = 1) -> TreadyInputs:
    """The base's inputs on a startup layout: the override button, held, starts the base without waiting."""
    return TreadyInputs(override_startup=bool(m.get_button_state(override_btn)))


def drive_inputs(m: MobileIO, actions: Mapping[int, str] = DRIVE_ACTIONS) -> TreadyInputs:
    """The base's inputs on a drive layout.

    Every Tready drive layout has: reset pose (b1), torque mode (b2), flipper height up and down (b5, b7), recenter
    flippers (b6), turn (a1), forward (a2) and one slider per flipper (a3-a6). ``actions`` maps the layout's other
    buttons to the ``TreadyInputs`` flag each sets while held, checked in order after reset and recenter. The default is
    the standard layout's rear up (b3) and flatten (b4); a layout that uses them for something else passes its own, or
    ``{}``.
    """
    handle_torque_toggle(m, TORQUE_BTN)
    torque = torque_inputs(m, TORQUE_BTN)

    if m.get_button_state(RESET_BTN):
        return TreadyInputs(home=True, **torque)
    if m.get_button_state(RECENTER_BTN):
        return TreadyInputs(align_flippers=True, **torque)
    for button, flag in actions.items():
        if m.get_button_state(button):
            return TreadyInputs(**{flag: True}, **torque)

    return TreadyInputs(
        base_motion=ChassisVelocity(m.get_axis_state(FORWARD_AXIS), m.get_axis_state(TURN_AXIS)),
        flippers=parse_flippers(m, HEIGHT_UP_BTN, HEIGHT_DOWN_BTN),
        **torque,
    )


def with_payloads(base: Callable[[MobileIO], TreadyInputs], *payloads: Any) -> Callable[[MobileIO], tuple]:
    """A parser for a ``TreadyMobileIO``: the base's inputs from ``base``, then one entry per payload.

    Each payload entry is a parser, called with the sample, or a fixed value (e.g. an idle input) returned as it is, the
    same object every time. Use a parser for inputs that code after the parser changes.
    """

    def parse(m: MobileIO) -> tuple:
        return (base(m), *(payload(m) if callable(payload) else payload for payload in payloads))

    return parse
