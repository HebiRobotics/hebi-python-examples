from __future__ import annotations

import copy
import json
import threading
from dataclasses import dataclass
from enum import Enum, auto
from pathlib import Path
from time import monotonic, time
from typing import TYPE_CHECKING

import numpy as np

from kits.tready.treaded_base import (
    TreadyAligningState,
    TreadyCompliantFlippersState,
    TreadyDeployedState,
    TreadyDeployingState,
    TreadyFlatteningState,
    TreadyHomingState,
    TreadyRearingState,
    TreadyStartupState,
    TreadyStowingState,
    TreadyTeleopState,
)
from kits.tready.treaded_base_core import (
    ChassisVelocity,
    TreadyEStopState,
    TreadyExitState,
    TreadyInputs,
)
from kits.tready.tready_utils import set_mobile_io_instructions

if TYPE_CHECKING:
    from collections.abc import Callable, Mapping
    from typing import Any, TypeAlias

    from hebi._internal.mobile_io import MobileIO

    from kits.common.state_machine import ControllerState

    from .treaded_base_core import TreadedBaseController

    # Parses one Mobile IO sample into one input per controller (None = no input this tick).
    MobileIOParser: TypeAlias = Callable[[MobileIO], tuple[Any, ...]]


class MobileIOModes(Enum):
    """Layouts that only a ``LayoutConfig.switch`` changes to, not a controller state."""

    ARM = auto()


@dataclass
class LayoutConfig:
    """A Mobile IO layout and how to read it.

    ``parser`` only runs once the tablet has confirmed the layout and, after that and after a dropout, once
    ``is_released``. Until then the updater sends its own held inputs. ``switch``, if given, returns the key of another
    layout config to show, or ``None``. It runs on each sample of a confirmed layout, including while holding, and must only
    read the Mobile IO.
    """

    layout_path: str | Path | None  # None keeps the current UI and only switches the parser
    parser: MobileIOParser
    switch: Callable[[MobileIO], object] | None = None
    button_outputs: Callable[[], Mapping[int, bool]] | None = None  # which button rings should be lit


def is_released(m: MobileIO, widgets: list[dict]) -> bool:
    """Whether every control in a layout is at rest: sticks and sliders that snap to 0 centered, and every button off."""
    for widget in widgets:
        if widget["type"] == "button":
            if any(m.get_button_state(int(channel[1:])) for channel in widget["channels"]):
                return False
        elif widget["type"] == "joystick" or (widget["type"] == "slider" and widget["parameters"].get("snap") == 0):
            # NaN (not reported yet) compares False, so it doesn't count as centered
            if not all(abs(m.get_axis_state(int(channel[1:]))) < 0.1 for channel in widget["channels"]):
                return False
    return True


def compose_layout(layout: list[dict], text: str, color: str) -> list[dict]:
    """A copy of ``layout`` that sets the status text and LED border color itself, so it can't arrive without them."""
    # The "led" widget covers the screen without blocking touches. First in the list, ahead of the controls.
    led = {"id": "led", "channels": ["led"], "type": "led", "x": -1.0, "y": -1.0, "width": 1.0, "height": 1.0}
    led["parameters"] = {"color": color}
    widgets = [copy.deepcopy(widget) for widget in layout if widget["type"] != "led"]
    for widget in widgets:
        if widget["type"] == "text display":
            widget["parameters"]["text"] = [text]
    return [led, *widgets]


class MobileIOUpdater:
    """Owns the Mobile IO for a demo: layouts, status text, LED, and input parsing.

    Thread model:

    * The ``*_handler`` / ``update_*`` methods are registered on a controller
      (see ``attach``) and run on that controller's control thread. They only
      record what should change and never talk to the Mobile IO.
    * ``poll()`` runs on the main thread. It sends any pending layout, labels
      and text, then reads the Mobile IO and runs the parser for the active
      layout.

    :param demo_config: Maps a state class (shown when entering that state) or a ``MobileIOModes`` member (shown when a
        layout config's ``switch`` returns it) to a ``LayoutConfig``, or to its ``(layout, parser)``. A layout of ``None``
        keeps the current UI and only switches the parser.
    :param quit_button: The button that quits, on every layout of the demo. It is read while the parser mustn't run.
    :param other_idle_inputs: One entry for each controller after the base: inputs that cause no motion or other change,
        sent while the parser mustn't run.
    :param alternates: Other layouts that may stay up when a state is entered, so that e.g. resuming after a dropout
        doesn't swap the controls under the operator's fingers.
    """

    CHARGE_NOW_VOLTAGE = 31.0  # [V]
    LOW_BATTERY_VOLTAGE = 32.0  # [V]
    LAYOUT_RETRY_S = 0.5
    DROPOUT_S = 0.9  # just under the controllers' 1 s input timeout
    CENTER_MSG_DELAY_S = 0.5

    def __init__(
        self,
        mobile_io: MobileIO,
        demo_config: Mapping[type[ControllerState] | MobileIOModes, LayoutConfig | tuple],
        *,
        quit_button: int,
        other_idle_inputs: tuple = (),
        alternates: Mapping[type[ControllerState], tuple] | None = None,
    ):
        self.m = mobile_io
        self.quit_button = quit_button
        self.layout_configs = {key: val if isinstance(val, LayoutConfig) else LayoutConfig(*val) for key, val in demo_config.items()}
        # Read now, so that a missing or broken layout file fails before anything moves
        self._layout_widgets = {
            key: json.loads(Path(layout_config.layout_path).read_text(encoding="utf-8"))
            for key, layout_config in self.layout_configs.items()
            if layout_config.layout_path is not None
        }
        self.alternates = dict(alternates or {})
        self.other_idle_inputs = tuple(other_idle_inputs)

        # Shared between the control thread (handlers) and the main thread (poll).
        self._lock = threading.Lock()
        self._pending_state: type[ControllerState] | None = None
        self._pending_axis_labels: dict[int, str] = {}
        self.base_msg = ""
        self.payload_msg = ""  # set by payload handlers (e.g. the sampler demo); guard with lock
        self.color = "transparent"
        self.voltage = 0.0
        self.voltage_update_time = 0.0
        self._last_torque_labels: list[str] | None = None  # control thread only

        # Main thread only
        self.active_key = None  # the layout the tablet last confirmed
        self._wanted_key = None  # a layout it hasn't confirmed yet
        self._retry_at = 0.0  # when an unacknowledged layout or button ring may be sent again
        self._held_since: float | None = None  # set while waiting for the controls to be released
        self._no_feedback_since: float | None = None
        self._sent_status: tuple[str, str] | None = None  # (text, LED color)
        self._sent_outputs: dict[int, bool] = {}

    def attach(self, base_control: TreadedBaseController):
        """Register this updater's handlers on the base controller. Call before ``start()``."""
        base_control.add_transition_handler(self.base_transition_handler)
        base_control.add_update_handler(self.update_voltage_reading)
        base_control.add_update_handler(self.update_torque_mode)
        base_control.add_update_handler(self.update_startup_msg_base)

    # ------------------------------------------------------------------
    # Control thread: record changes only
    # ------------------------------------------------------------------

    def layout_transition_handler(self, controller, new_state: ControllerState):
        """Switch layout/parser if ``new_state`` has one. Register on any controller (e.g. a payload)."""
        with self._lock:
            # Layouts can also be keyed by a MobileIOModes member, which only a layout config's switch changes to
            for key in self.layout_configs:
                if isinstance(key, type) and isinstance(new_state, key):
                    self._pending_state = key
                    self._pending_axis_labels.clear()  # they were for the previous layout
                    break

    def set_payload_status(self, msg: str, color: str | None = None):
        """Set the "Payload:" status line (and optionally the LED color). Safe from any thread."""
        with self._lock:
            self.payload_msg = msg
            if color is not None:
                self.color = color

    def base_transition_handler(self, controller: TreadedBaseController, new_state: ControllerState):
        self.layout_transition_handler(controller, new_state)
        with self._lock:
            match new_state:
                case TreadyDeployingState():
                    self.base_msg = "Robot Deploying\nPlease wait..."
                    self.color = "blue"

                case TreadyDeployedState() | TreadyStowingState():
                    self.base_msg = ""

                case TreadyHomingState():
                    self.base_msg = "Robot Homing Sequence\nPlease wait..."
                    self.color = "blue"

                case TreadyAligningState():
                    self.base_msg = "Robot Flippers Centering\nPlease wait..."
                    self.color = "blue"

                case TreadyFlatteningState():
                    self.base_msg = "Robot Flippers Flattening\nPlease wait..."
                    self.color = "blue"

                case TreadyRearingState():
                    self.base_msg = "Robot Rearing Up\nPlease wait..."
                    self.color = "blue"

                case TreadyStartupState() as startup:
                    self.base_msg = self._startup_msg(startup)
                    if startup.unlocked_flippers:
                        self.color = "yellow"

                case TreadyTeleopState():
                    self.base_msg = "Robot Ready to Control"
                    self.color = "green"

                case TreadyEStopState():
                    self.base_msg = "Emergency Stop Activated"
                    self.color = "red"

                case TreadyExitState():
                    self.base_msg = "Demo Stopped"
                    self.color = "red"

                case _:
                    self.base_msg = ""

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
            with self._lock:
                for i, label in enumerate(labels):
                    self._pending_axis_labels[i + 3] = label

    def update_startup_msg_base(self, controller: TreadedBaseController, state: ControllerState):
        if isinstance(state, TreadyStartupState):
            msg = self._startup_msg(state)
            with self._lock:
                self.base_msg = msg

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
    # Main thread: talk to the Mobile IO
    # ------------------------------------------------------------------

    def _flush_layout(self):
        with self._lock:
            state, self._pending_state = self._pending_state, None
        if state is not None:
            current = self.active_key if self._wanted_key is None else self._wanted_key
            self._wanted_key = current if current in self.alternates.get(state, ()) else state
            self._retry_at = 0.0

        # Don't block on a tablet that isn't there
        if self._wanted_key is None or monotonic() < self._retry_at or self._no_feedback_since is not None:
            return

        layout_config = self.layout_configs[self._wanted_key]
        if layout_config.layout_path is not None:
            print(f'Sending layout to Mobile IO: "{layout_config.layout_path}"')
            msg, color = self._status()
            layout = compose_layout(self._layout_widgets[self._wanted_key], msg, color)
            if not self.m.send_layout(layout=layout):
                print("[mobileIO] Layout not confirmed, retrying")
                self._retry_at = monotonic() + self.LAYOUT_RETRY_S
                return
            print("[mobileIO] " + msg)
            self._sent_status = (msg, color)
            # A new layout clears the button rings: send them again
            self._sent_outputs = {}
            self._retry_at = 0.0
            self._held_since = monotonic()
        self.active_key, self._wanted_key = self._wanted_key, None

    def _status(self) -> tuple[str, str]:
        with self._lock:
            # voltage is 0 until the first reading, which isn't a low battery
            if 0 < self.voltage < self.CHARGE_NOW_VOLTAGE:
                msg = f"CHARGE NOW! {self.voltage:.2f}V"
            elif 0 < self.voltage < self.LOW_BATTERY_VOLTAGE:
                msg = f"Low Battery: {self.voltage:.2f}V"
            else:
                msg = f"Battery: {self.voltage:.2f}V"
            if self.base_msg != "":
                msg += f"\nBase: {self.base_msg}"
            if self.payload_msg != "":
                msg += f"\nPayload: {self.payload_msg}"
            color = self.color
        if self.active_key is not None and self._held_since is not None and monotonic() - self._held_since > self.CENTER_MSG_DELAY_S:
            msg += "\nCenter the sticks, release the buttons and turn Torque off to continue"
        return msg, color

    def _flush_button_outputs(self):
        if self.active_key is None or self._wanted_key is not None or self._no_feedback_since is not None:
            return
        layout_config = self.layout_configs[self.active_key]
        if layout_config.button_outputs is None or monotonic() < self._retry_at:
            return
        for button, lit in layout_config.button_outputs().items():
            if self._sent_outputs.get(button) == lit:
                continue
            if self.m.set_button_output(button, int(lit)):
                self._sent_outputs[button] = lit
            else:
                self._retry_at = monotonic() + self.LAYOUT_RETRY_S

    def flush(self):
        """Send any pending layout, axis labels, status text and LED color to the Mobile IO."""
        self._flush_layout()
        self._flush_button_outputs()

        with self._lock:
            labels, self._pending_axis_labels = self._pending_axis_labels, {}
        for axis, label in labels.items():
            self.m.set_axis_label(axis, label, blocking=False)

        status = self._status()
        msg, color = status
        if self._sent_status is None or msg != self._sent_status[0]:
            set_mobile_io_instructions(self.m, msg, color)
        elif color != self._sent_status[1]:
            self.m.set_led_color(color, blocking=False)
        self._sent_status = status

    def poll(self, timeout_ms: float = 100.0) -> tuple[Any, ...] | None:
        """Send pending UI changes, then parse one Mobile IO sample.

        Returns ``None`` if no new sample arrived within ``timeout_ms``, or if there is nothing to send yet. While a
        layout is unconfirmed, or until its controls are released after it arrives or after a dropout, returns inputs
        that cause no motion.
        """
        self.flush()
        m = self.m

        if not m.update(timeout_ms):
            if self._no_feedback_since is None:
                self._no_feedback_since = monotonic()
            return None

        if self._no_feedback_since is not None:
            gap, self._no_feedback_since = monotonic() - self._no_feedback_since, None
            if gap > self.DROPOUT_S:
                # Decided here and not from the controllers: each has its own timeout, and one may not have tripped
                self._held_since = monotonic()

        if self._wanted_key is not None or self.active_key is None:
            return self._held_inputs(m)

        layout_config = self.layout_configs[self.active_key]
        if layout_config.switch is not None and (key := layout_config.switch(m)) is not None:
            self._wanted_key, self._retry_at = key, 0.0
            return self._held_inputs(m)
        if self._held_since is not None and not is_released(m, self._layout_widgets.get(self.active_key, [])):
            return self._held_inputs(m)
        self._held_since = None
        return layout_config.parser(m)

    def _held_inputs(self, m: MobileIO) -> tuple | None:
        """Inputs to send while the parser mustn't run: nothing moves, and only Quit is read."""
        # No base input before the first layout is confirmed: it would end startup before the operator has seen anything
        base = None if self.active_key is None else TreadyInputs(quit=bool(m.get_button_state(self.quit_button)))
        held = (base, *self.other_idle_inputs)
        return None if all(inputs is None for inputs in held) else held

    def parse_mobile_io_feedback(self, m: MobileIO | None = None, timeout_ms: float = 0.0):
        """Deprecated: use ``poll()``."""
        return self.poll(timeout_ms)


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
        "quit_demo_btn": 8,
    }

    quit = m.get_button_state(mapping["quit_demo_btn"])
    override_startup = m.get_button_state(mapping["override_base_btn"])

    return (TreadyInputs(quit=quit, override_startup=override_startup),)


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
        "quit_demo_btn": 8,
        "turn_joy": 1,
        "forward_joy": 2,
    }

    handle_torque_toggle(m, mapping["torque_btn"])
    torque = torque_inputs(m, mapping["torque_btn"])

    if m.get_button_state(mapping["quit_demo_btn"]):
        return (TreadyInputs(quit=True),)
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
