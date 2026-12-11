"""Mobile IO helpers shared by the kit demos, and :class:`MobileIODevice`, the Mobile IO as an input device."""

from __future__ import annotations

import copy
import json
import sys
import threading
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from time import monotonic, sleep
from typing import TYPE_CHECKING, Any, TypeVar

import numpy as np
from hebi.util import create_mobile_io

from kits.common.input_device import InputDevice, as_controller_list

if TYPE_CHECKING:
    from collections.abc import Callable, Hashable, Sequence

    import hebi
    from hebi._internal.mobile_io import MobileIO

    from kits.common.state_machine import Controller


def wait_for_mobile_io(lookup: hebi.Lookup, family: str, name: str = "mobileIO", reset_every: int = 10) -> MobileIO:
    """Wait until the Mobile IO ``family``/``name`` is found, and return it.

    Resets the lookup every ``reset_every`` tries, in case it missed the
    device. Ctrl+C exits the program, since nothing has started yet.
    """
    print("Looking for mobileIO device...")
    tries = 0
    while (m := create_mobile_io(lookup, family, name)) is None:
        try:
            print(f"Waiting for mobileIO device '{family}/{name}' to come online...")
            tries += 1
            if tries % reset_every == 0:
                lookup.reset()
            sleep(1)
        except KeyboardInterrupt:
            sys.exit()
    print("mobileIO device found.")
    return m


def set_mobile_io_instructions(mobile_io: MobileIO, message: str, color: str | None = None) -> None:
    """Show ``message`` as the Mobile IO's text (and print it), and set its LED ``color`` if given. Doesn't block."""
    if color is not None:
        mobile_io.set_led_color(color, blocking=False)
    mobile_io.clear_text(blocking=False)
    mobile_io.add_text(message, blocking=False)
    print("[mobileIO] " + message)


def send_layout_until_acked(mobile_io: MobileIO, layout_file: str | Path) -> None:
    """Send a layout file, and send it again until the Mobile IO acknowledges it.

    A send that isn't acknowledged may not have been applied, so the controls
    on screen wouldn't be known. For demos without a :class:`MobileIODevice`.
    """
    while not mobile_io.send_layout(layout_file=str(layout_file)):
        print("Mobile IO didn't acknowledge the layout, sending it again...")


@dataclass
class LayoutConfig:
    """A Mobile IO layout and how to read it.

    ``parser`` only runs once the Mobile IO has confirmed the layout, and only on samples where every axis on the
    layout has a value. Otherwise the device returns its idle inputs.
    ``switch``, if given, returns the key of another layout config to show, or ``None``. It runs on each sample of a
    confirmed layout and must only read the Mobile IO.

    The layout file is read when the config is made, so a missing or broken file fails before anything moves.
    """

    layout_path: Path
    parser: Callable[[MobileIO], Any]
    switch: Callable[[MobileIO], object] | None = None
    button_outputs: Callable[[], Mapping[int, bool]] | None = None  # which button rings should be lit
    widgets: list[dict] = field(init=False, repr=False)  # the layout file's widgets
    axes: list[int] = field(init=False, repr=False)  # the axis channels they use

    def __post_init__(self):
        self.layout_path = Path(self.layout_path)
        self.widgets = json.loads(self.layout_path.read_text(encoding="utf-8"))
        self.axes = layout_axes(self.widgets)


def layout_axes(widgets: list[dict]) -> list[int]:
    """The axis channels a layout's widgets use."""
    return [int(channel[1:]) for widget in widgets for channel in widget["channels"] if channel[0] == "a"]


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


I = TypeVar("I")
_ONLY_LAYOUT = "layout"  # the key of a device's only layout


class MobileIODevice(InputDevice[I]):
    """A phone or tablet running Mobile IO, as the :class:`~kits.common.input_device.InputDevice` for a demo.

    Owns the Mobile IO: the layout on screen, the status text and LED, labels
    and button rings, and reading each sample into the controllers' inputs.

    A demo with one layout passes its file and parser::

        MobileIODevice(m, LAYOUT_FILE, parse, quit_button=8)

    A demo whose layout follows its controllers' states passes a mapping
    instead, from a state class (shown when a controller enters that state)
    or any other key that a ``LayoutConfig.switch`` returns, to a
    ``LayoutConfig``.

    The quit button is read on every sample, on every layout, and ends
    ``run``. Until the Mobile IO has confirmed the first layout, the device
    returns no inputs at all, so no controller acts on them before the
    operator has seen the controls (their input timeouts hold them). After
    that, each other sample goes to the active layout's parser, except while
    a new layout is unconfirmed or a sample is missing one of its axes; the
    device then returns ``idle_inputs``: inputs that cause no motion or other
    change (``None`` sends nothing).

    Thread model:

    * Handlers (see ``attach``) and ``set_*`` run on any thread, usually a
      controller's control thread. They only record what should change.
    * ``start``, ``poll``, ``flush`` and ``close`` run on the main thread and
      are the only code that talks to the Mobile IO. Layout sends never
      block: an unacknowledged one is sent again ``LAYOUT_RETRY_S`` later,
      and not at all while the Mobile IO is gone.

    :param alternates: Maps a state class to other layout keys that may stay up when that state is entered, so that
        e.g. resuming after a dropout doesn't swap the controls under the operator's fingers.
    :param timeout_ms: How long ``poll()`` waits for a sample. Use 0 when the demo's ``step`` already paces the main
        loop.
    :param reset_ui_on_close: Restore the Mobile IO's default layout when the demo ends.
    """

    LAYOUT_RETRY_S = 0.5

    def __init__(
        self,
        m: MobileIO,
        layouts: str | Path | Mapping[Hashable, LayoutConfig],
        parser: Callable[[MobileIO], I] | None = None,
        *,
        quit_button: int,
        idle_inputs: Any = None,
        alternates: Mapping[type, tuple] | None = None,
        timeout_ms: float = 100.0,
        reset_ui_on_close: bool = False,
    ):
        self.m = m
        self.quit_button = quit_button
        self.idle_inputs = idle_inputs
        self.alternates = dict(alternates or {})
        self.timeout_ms = timeout_ms
        self.reset_ui_on_close = reset_ui_on_close
        self.quit_requested = False
        if isinstance(layouts, Mapping):
            self.layout_configs = dict(layouts)
        else:
            assert parser is not None, "a single layout needs its parser"
            self.layout_configs = {_ONLY_LAYOUT: LayoutConfig(Path(layouts), parser)}
        for key, layout_config in self.layout_configs.items():
            if not isinstance(layout_config, LayoutConfig):
                raise TypeError(f"The layout for {key!r} must be a LayoutConfig, not {type(layout_config).__name__}")

        # Shared between threads: guard with _lock
        self._lock = threading.Lock()
        self._pending_state: type | None = None
        self._pending_labels: dict[tuple[str, int], str] = {}
        self._status_lines: dict[str, str] = {}  # by line name
        self.color = "transparent"

        # Main thread only
        self.active_key = None  # the layout the Mobile IO last confirmed
        self._wanted_key = None if isinstance(layouts, Mapping) else _ONLY_LAYOUT  # a layout it hasn't confirmed yet
        self._retry_at = 0.0  # when an unacknowledged layout or button ring may be sent again
        self._no_feedback_since: float | None = None
        self._sent_status: tuple[str, str] | None = None  # (text, LED color)
        self._sent_outputs: dict[int, bool] = {}

    def attach(self, controllers: Controller[Any, Any] | Sequence[Controller[Any, Any]]):
        """Add ``layout_transition_handler`` to the controller, or to each in a sequence, if layouts follow states."""
        if not any(isinstance(key, type) for key in self.layout_configs):
            return
        for controller in as_controller_list(controllers):
            controller.add_transition_handler(self.layout_transition_handler)

    def start(self):
        """Send the first layout, if it is known yet, until the Mobile IO confirms it. Otherwise ``poll()`` sends it."""
        while self._wanted_key is not None:
            self._flush_layout()
            if self._wanted_key is not None:
                sleep(self.LAYOUT_RETRY_S)

    def close(self):
        """Say on the Mobile IO that the demo stopped, in place of every status line."""
        if self.reset_ui_on_close:
            self.m.resetUI()
            self._sent_status = None  # the text and LED are cleared too
        with self._lock:
            self._status_lines.clear()
        self.set_status("Demo stopped.", "red")
        self.flush()

    # ------------------------------------------------------------------
    # Any thread: record changes only
    # ------------------------------------------------------------------

    def layout_transition_handler(self, controller, new_state):
        """Switch layout and parser if ``new_state`` has a layout. Add to any controller (``attach`` does)."""
        with self._lock:
            for key in self.layout_configs:
                if isinstance(key, type) and isinstance(new_state, key):
                    self._pending_state = key
                    self._pending_labels.clear()  # they were for the previous layout
                    break

    def set_status(self, msg: str, color: str | None = None, line: str = ""):
        """Set a line of the status text (and optionally the LED color).

        With several controllers, each can have its own ``line``, shown as
        "<line>: <msg>". The unnamed line is shown as it is. Lines show in the
        order they were first set, and an empty ``msg`` hides one.
        """
        with self._lock:
            self._status_lines[line] = msg
            if color is not None:
                self.color = color

    def set_axis_label(self, axis: int, label: str):
        """Label an axis on the current layout. A layout change drops labels that haven't been sent."""
        with self._lock:
            self._pending_labels[("axis", axis)] = label

    def set_button_label(self, button: int, label: str):
        """Label a button on the current layout. A layout change drops labels that haven't been sent."""
        with self._lock:
            self._pending_labels[("button", button)] = label

    def _status(self) -> tuple[str, str]:
        """The status text and LED color to show. Subclasses may add to it."""
        with self._lock:
            text = "\n".join(f"{line}: {msg}" if line else msg for line, msg in self._status_lines.items() if msg)
            return text, self.color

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

        # Don't block on a Mobile IO that isn't there
        if self._wanted_key is None or monotonic() < self._retry_at or self._no_feedback_since is not None:
            return

        layout_config = self.layout_configs[self._wanted_key]
        print(f'Sending layout to Mobile IO: "{layout_config.layout_path}"')
        msg, color = self._status()
        if not self.m.send_layout(layout=compose_layout(layout_config.widgets, msg, color)):
            print("[mobileIO] Layout not confirmed, retrying")
            self._retry_at = monotonic() + self.LAYOUT_RETRY_S
            return
        print("[mobileIO] " + msg)
        self._sent_status = (msg, color)
        # A new layout clears the button rings: send them again
        self._sent_outputs = {}
        self._retry_at = 0.0
        self.active_key, self._wanted_key = self._wanted_key, None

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
        """Send any pending layout, labels, button rings, status text and LED color to the Mobile IO."""
        self._flush_layout()
        self._flush_button_outputs()

        with self._lock:
            labels, self._pending_labels = self._pending_labels, {}
        for (kind, index), label in labels.items():
            if kind == "axis":
                self.m.set_axis_label(index, label, blocking=False)
            else:
                self.m.set_button_label(index, label, blocking=False)

        status = self._status()
        msg, color = status
        if self._sent_status is None or msg != self._sent_status[0]:
            set_mobile_io_instructions(self.m, msg, color)
        elif color != self._sent_status[1]:
            self.m.set_led_color(color, blocking=False)
        self._sent_status = status

    def poll(self, timeout_ms: float | None = None) -> I | None:
        """Send pending UI changes, then read one Mobile IO sample.

        Returns ``None`` if no sample arrived within ``timeout_ms`` (default: the device's), on Quit, or before the
        first layout is confirmed. While the parser mustn't run after that, returns the idle inputs.
        """
        self.flush()
        m = self.m
        if not m.update(self.timeout_ms if timeout_ms is None else timeout_ms):
            if self._no_feedback_since is None:
                self._no_feedback_since = monotonic()
            return None
        self._no_feedback_since = None

        if m.get_button_state(self.quit_button):
            self.quit_requested = True
            return None
        if self._wanted_key is not None or self.active_key is None:
            return self._idle_inputs()

        layout_config = self.layout_configs[self.active_key]
        if layout_config.switch is not None and (key := layout_config.switch(m)) is not None:
            self._wanted_key, self._retry_at = key, 0.0
            return self._idle_inputs()
        # The first sample after a layout change can still be from the previous layout, with NaN on axes it didn't have
        if any(np.isnan(m.get_axis_state(axis)) for axis in layout_config.axes):
            return self._idle_inputs()
        return layout_config.parser(m)

    def _idle_inputs(self) -> I | None:
        """Inputs to return while the parser mustn't run: none before the first layout is confirmed."""
        return None if self.active_key is None else self.idle_inputs
