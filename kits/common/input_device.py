"""Operator input devices, and the main loop that feeds one to a controller.

A demo's controller doesn't care where its inputs come from. An
:class:`InputDevice` is anything that reads an operator device (a phone
running Mobile IO, a haptic arm, ...) into the controller's input type, and
that may show the controller's state back on the device (button labels, force
feedback). With every device behind the same interface, switching a demo to
another device means constructing a different one::

    device = SomeDevice(...)
    run(controller, device)
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Protocol, TypeVar, runtime_checkable

if TYPE_CHECKING:
    from .state_machine import Controller

I = TypeVar("I")


@runtime_checkable
class InputDevice(Protocol[I]):
    """An operator device that produces one controller's inputs.

    :meth:`attach` runs once, before anything starts. :meth:`start`,
    :meth:`poll`, :meth:`flush` and :meth:`close` run on the main thread
    (see :func:`run`).
    """

    #: Set when the operator asks to quit (e.g. a quit button); ``run`` then stops.
    quit_requested: bool

    def attach(self, controller: Controller[Any, I]) -> None:
        """Add the controller handlers the device needs to show its state (labels, force feedback)."""
        ...

    def start(self) -> None:
        """Start anything the device runs in the background. Called before the controller starts."""
        ...

    def poll(self) -> I | None:
        """The next input sample, or ``None`` if none arrived (the controller's input timeout counts those).

        Waits up to about 0.1 s, which paces the main loop. Must be the only
        code that reads the device's inputs: some devices consume button
        events when read.
        """
        ...

    def flush(self) -> None:
        """Send anything the controller's handlers asked to show on the device. Called after every ``poll``."""
        ...

    def close(self) -> None:
        """Leave the device safe and stop its background work. Called last, also after an error."""
        ...


def run(controller: Controller[Any, I], device: InputDevice[I]) -> None:
    """Attach the device, start both, and feed the device's inputs to the controller until either stops.

    Ctrl+C stops it too. The controller is stopped before the device is closed.
    """
    device.attach(controller)
    started = False
    # Start inside the try: a device's background thread may not be a daemon,
    # so the program would hang if anything after it failed without close().
    try:
        device.start()
        controller.start()
        started = True
        while controller.running and not device.quit_requested:
            if (inputs := device.poll()) is not None:
                controller.receive_inputs(inputs)
            device.flush()
    except KeyboardInterrupt:
        pass
    finally:
        if started:
            controller.stop()
        device.close()
