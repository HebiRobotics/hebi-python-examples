"""A gamepad on the network as a gamepadIO: it looks like a Mobile IO, but is feedback only.

It has sticks, triggers and buttons, read with the Mobile IO API (``get_axis_state``,
``get_button_state``, ``get_button_diff``), and no layouts, text or LEDs. So a demo reads it
with a :class:`GamepadDevice` rather than a :class:`~kits.common.mobile_io.MobileIODevice`.
Find it with :func:`~kits.common.mobile_io.wait_for_mobile_io`.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Generic, TypeVar

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence

    from hebi._internal.mobile_io import MobileIO

    from kits.common.state_machine import Controller

I = TypeVar("I")


class GamepadDevice(Generic[I]):
    """A gamepadIO as the :class:`~kits.common.input_device.InputDevice` for one controller.

    ``parser`` turns each sample into the controller's inputs. There is nothing to show on a
    gamepad and no quit button: another device in a :class:`~kits.common.input_device.DeviceGroup`
    ends the demo.

    :param timeout_ms: How long ``poll()`` waits for a sample. The default, 0, suits a gamepad
        polled after a device that paces the main loop.
    """

    def __init__(self, m: MobileIO, parser: Callable[[MobileIO], I], *, timeout_ms: float = 0.0):
        self.m = m
        self.parser = parser
        self.timeout_ms = timeout_ms
        self.quit_requested = False

    def attach(self, controllers: Controller[Any, Any] | Sequence[Controller[Any, Any]]) -> None:
        """Nothing to show on a gamepad."""

    def start(self) -> None:
        """Nothing to send to a gamepad."""

    def poll(self) -> I | None:
        """The next sample's inputs, or ``None`` if none arrived (the controller's input timeout counts those)."""
        if not self.m.update(self.timeout_ms):
            return None
        return self.parser(self.m)

    def flush(self) -> None:
        """Nothing to send to a gamepad."""

    def close(self) -> None:
        """Nothing to leave behind on a gamepad."""
