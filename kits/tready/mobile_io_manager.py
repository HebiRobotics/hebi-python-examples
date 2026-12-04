from __future__ import annotations

import copy
import json
from enum import Enum, auto
import threading
from dataclasses import dataclass
from pathlib import Path
from time import monotonic, time

from kits.tready.treaded_base import (
    TreadyAligningState,
    TreadyCompliantFlippersState,
    TreadyEStopState,
    TreadyExitState,
    TreadyFlatteningState,
    TreadyHomingState,
    TreadyRearingState,
    TreadyStartupState,
    TreadyTeleopState,
)

from .treaded_base_core import (
    ChassisVelocity,
    ControllerState,
    TreadyInputs,
)
from kits.tready.tready_utils import set_mobile_io_instructions

import numpy as np

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from typing import Callable, Mapping
    from hebi._internal.mobile_io import MobileIO
    from .treaded_base import TreadedBaseController


class MobileIOModes(Enum):
    STARTUP = auto()
    DRIVE = auto()
    DEPLOYING = auto()
    DEPLOYED = auto()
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
    parser: Callable[[MobileIO], tuple]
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
    """Owns the Mobile IO: layouts, status text, LED, and input parsing.

    The handlers run on the base's control thread and only record what should be shown. ``flush()`` is the only place
    that sends layouts, status text and the LED, and runs on the main thread (from ``parse_mobile_io_feedback``).

    :param demo_config: Maps a state class (shown when entering that state) or a ``MobileIOModes`` member (shown when a
        layout config's ``switch`` returns it) to a ``LayoutConfig``, or to its ``(layout, parser)``.
    :param quit_button: The button that quits, on every layout of the demo. It is read while the parser mustn't run.
    :param alternates: Other layouts that may stay up when a state is entered, so that e.g. resuming after a dropout
        doesn't swap the controls under the operator's fingers.
    """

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
        # While holding, one entry for each controller after the base: inputs that cause no motion or other change
        self.other_idle_inputs = tuple(other_idle_inputs)

        # Shared with the control thread
        self._lock = threading.Lock()
        self._pending_state: type[ControllerState] | None = None
        self._pending_axis_labels: dict[int, str] = {}
        self.base_msg = ""
        self.color = "transparent"
        self.voltage = 0
        self.voltage_update_time = 0.0
        self._last_torque_labels = None  # control thread only

        # Main thread only
        self.active_key = None  # the layout the tablet last confirmed
        self._wanted_key = None  # a layout it hasn't confirmed yet
        self._retry_at = 0.0  # when an unacknowledged layout or button ring may be sent again
        self._held_since: float | None = None  # set while waiting for the controls to be released
        self._no_feedback_since: float | None = None
        self._sent_status: tuple[str, str] | None = None  # (text, LED color)
        self._sent_outputs: dict[int, bool] = {}

    # ------------------------------------------------------------------ main thread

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
            msg = f"Battery: {self.voltage:.2f}V"
            if self.base_msg != "":
                msg += f"\nBase: {self.base_msg}"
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

    def parse_mobile_io_feedback(self, m: MobileIO, timeout_ms=0.0):
        """Send pending UI changes, then parse one sample. ``None`` means no sample arrived."""
        self.flush()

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

    # ------------------------------------------------------------------ control thread: record changes only

    # Runs when base changes state
    def base_transition_handler(self, controller: TreadedBaseController, new_state: ControllerState):
        with self._lock:
            # Layouts can also be keyed by a MobileIOModes member, which only a parser switches to
            for key in self.layout_configs:
                if isinstance(key, type) and isinstance(new_state, key):
                    self._pending_state = key
                    self._pending_axis_labels.clear()  # they were for the previous layout
                    break
            self._record_status(new_state)

    def _record_status(self, new_state: ControllerState):
        match new_state:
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
                if len(startup.unlocked_flippers) > 0:
                    self.color = "yellow"
                    self.base_msg = "     ".join(f"- Flipper {i + 1} is wound \n" for i in startup.unlocked_flippers)
                else:
                    self.base_msg = ""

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

    # Updates axis labels for torque mode sliders
    def update_torque_mode(self, controller: TreadedBaseController, state: ControllerState):

        # Compare with the labels last sent: torque_labels_changed is set per input on the main thread,
        # so two inputs between control ticks would hide a change
        if isinstance(state, TreadyCompliantFlippersState):
            labels = list(state.torque_labels)
            if labels != self._last_torque_labels:
                self._last_torque_labels = labels
                with self._lock:
                    for i, label in enumerate(labels):
                        self._pending_axis_labels[i + 3] = label
        else:
            self._last_torque_labels = None

    # Updates the base startup message
    def update_startup_msg_base(self, controller: TreadedBaseController, state: ControllerState):
        if isinstance(state, TreadyStartupState):
            with self._lock:
                self.base_msg = "     ".join(f"- Flipper {i + 1} is wound \n" for i in state.unlocked_flippers)

    # Updates the voltage reading
    def update_voltage_reading(self, controller: TreadedBaseController, state: ControllerState):
        t_now = time()
        if t_now > self.voltage_update_time:
            self.voltage_update_time = t_now + 10.0  # update every 10 seconds
            voltage = np.mean(controller.base.last_feedback.voltage)
            with self._lock:
                self.voltage = voltage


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

    Layouts that reuse buttons 3/4 for something else pass ``None`` for ``rear_up_btn``/``flatten_btn``.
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
        "front_left_slider": 3,
        "front_right_slider": 4,
        "back_left_slider": 5,
        "back_right_slider": 6,
    }

    def change_to_torque_mode(m: MobileIO):
        # Not acknowledged: waiting here would stall the input loop. A lost send leaves a slider in the wrong mode.
        axis_vals = [0, -0.5, 1, 1]
        for i in range(3, 7):
            m.set_snap(i, np.nan, blocking=False)
            m.set_axis_value(i, axis_vals[i - 3], blocking=False)

    # Leaving torque mode needs nothing: the base re-enters Teleop, which sends the layout again with its snaps and labels
    if m.get_button_diff(mapping["torque_btn"]) == 1:
        change_to_torque_mode(m)
    if m.get_button_state(mapping["quit_demo_btn"]):
        return (TreadyInputs(quit=True),)
    if m.get_button_state(mapping["reset_pose_btn"]):
        return (
            TreadyInputs(
                home=True,
                torque_mode=m.get_button_state(mapping["torque_btn"]),
                torque_toggle=(m.get_button_diff(mapping["torque_btn"]) != 0.0),
            ),
        )
    if m.get_button_state(mapping["recenter_btn"]):
        return (
            TreadyInputs(
                align_flippers=True,
                torque_mode=m.get_button_state(mapping["torque_btn"]),
                torque_toggle=(m.get_button_diff(mapping["torque_btn"]) != 0.0),
            ),
        )
    if mapping["rear_up_btn"] is not None and m.get_button_state(mapping["rear_up_btn"]):
        return (
            TreadyInputs(
                rear_up=True,
                torque_mode=m.get_button_state(mapping["torque_btn"]),
                torque_toggle=(m.get_button_diff(mapping["torque_btn"]) != 0.0),
            ),
        )
    if mapping["flatten_btn"] is not None and m.get_button_state(mapping["flatten_btn"]):
        return (
            TreadyInputs(
                flatten_flippers=True,
                torque_mode=m.get_button_state(mapping["torque_btn"]),
                torque_toggle=(m.get_button_diff(mapping["torque_btn"]) != 0.0),
            ),
        )

    chassis_velocity = ChassisVelocity(
        m.get_axis_state(mapping["forward_joy"]),
        m.get_axis_state(mapping["turn_joy"]),
    )
    height_up = m.get_button_state(mapping["height_up_btn"])
    height_down = m.get_button_state(mapping["height_down_btn"])
    height = height_up - height_down
    if height != 0:
        flippers = [-height / 2] * 4
    else:
        flippers = [
            m.get_axis_state(mapping["front_left_slider"]),
            m.get_axis_state(mapping["front_right_slider"]),
            m.get_axis_state(mapping["back_left_slider"]),
            m.get_axis_state(mapping["back_right_slider"]),
        ]

    return (
        TreadyInputs(
            base_motion=chassis_velocity,
            flippers=flippers,
            torque_mode=m.get_button_state(mapping["torque_btn"]),
            torque_toggle=(m.get_button_diff(mapping["torque_btn"]) != 0.0),
        ),
    )
