"""Operator input devices, and the main loop that feeds one to its controllers.

A demo's controller doesn't care where its inputs come from. An
:class:`InputDevice` is anything that reads an operator device (a phone
running Mobile IO, a haptic arm, ...) into the controller's input type, and
that may show the controller's state back on the device (button labels, force
feedback). With every device behind the same interface, switching a demo to
another device means constructing a different one::

    device = SomeDevice(...)
    run(controller, device)

One device can also drive several controllers (e.g. a base and an arm from
one phone). Its :meth:`~InputDevice.poll` then returns one input per
controller, in the same order::

    run([base_control, arm_control], device, log_dir=LOG_DIR)
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING, Any, Protocol, TypeVar, runtime_checkable

if TYPE_CHECKING:
    from pathlib import Path

I = TypeVar("I")


class RunnableController(Protocol):
    """What :func:`run` needs from a controller. Every ``kits.common.state_machine.Controller`` has it."""

    name: str

    @property
    def running(self) -> bool: ...

    def start(self) -> None: ...

    def stop(self) -> None: ...

    def receive_inputs(self, inputs: Any) -> None: ...

    def start_logging(self, directory: str, prefix: str) -> None: ...


@runtime_checkable
class InputDevice(Protocol[I]):
    """An operator device that produces a controller's inputs.

    ``I`` is what :meth:`poll` returns: the controller's input or, for a
    device that drives several controllers, a tuple with one input (or
    ``None``) per controller.

    :meth:`attach` runs once, before anything starts. :meth:`start`,
    :meth:`poll`, :meth:`flush` and :meth:`close` run on the main thread
    (see :func:`run`).
    """

    #: Set when the operator asks to quit (e.g. a quit button); ``run`` then stops.
    quit_requested: bool

    def attach(self, controllers: Any) -> None:
        """Given what ``run`` was given (a controller, or a sequence of them), add the handlers the device needs to show their state (labels, force feedback)."""
        ...

    def start(self) -> None:
        """Start anything the device runs in the background. Called before the controllers start."""
        ...

    def poll(self) -> I | None:
        """The next input sample, or ``None`` if none arrived (the controllers' input timeouts count those).

        Waits up to about 0.1 s, which paces the main loop. Must be the only
        code that reads the device's inputs: some devices consume button
        events when read.
        """
        ...

    def flush(self) -> None:
        """Send anything the controllers' handlers asked to show on the device. Called after every ``poll``."""
        ...

    def close(self) -> None:
        """Leave the device safe and stop its background work. Called last, also after an error."""
        ...


def run(
    controllers: RunnableController | Sequence[RunnableController],
    device: InputDevice[Any],
    *,
    log_dir: str | Path | None = None,
) -> None:
    """Attach the device, start it and the controllers, and feed them the device's inputs until one stops.

    ``controllers`` is one controller, or a sequence of them. For a sequence,
    each ``device.poll()`` returns a tuple with one entry per controller, in
    the same order. An entry of ``None`` means "no input for this controller
    this sample"; a controller that keeps getting ``None`` times out into its
    disconnected state.

    ``log_dir``, if given, gets one HEBI log per controller, named after it.

    The demo ends when the device sets ``quit_requested``, on Ctrl+C, or when
    any controller stops running. The controllers then stop in reverse order,
    and the device closes last.
    """
    group = list(controllers) if isinstance(controllers, Sequence) else [controllers]
    device.attach(controllers)
    started: list[RunnableController] = []
    # Start inside the try: a device's background thread may not be a daemon,
    # so the program would hang if anything after it failed without close().
    try:
        device.start()
        for controller in group:
            if log_dir is not None:
                controller.start_logging(str(log_dir), controller.name.lower() or "log")
            controller.start()
            started.append(controller)

        while all(c.running for c in group) and not device.quit_requested:
            inputs = device.poll()
            if inputs is not None and not device.quit_requested:
                _feed(controllers, group, inputs)
            device.flush()
    except KeyboardInterrupt:
        pass
    finally:
        for controller in reversed(started):
            controller.stop()
        device.close()


def _feed(controllers: RunnableController | Sequence[RunnableController], group: list[RunnableController], inputs: Any) -> None:
    if not isinstance(controllers, Sequence):
        group[0].receive_inputs(inputs)
        return
    if len(inputs) != len(group):
        raise ValueError(f"The device returned {len(inputs)} inputs for {len(group)} controllers")
    for controller, controller_inputs in zip(group, inputs, strict=True):
        if controller_inputs is not None:
            controller.receive_inputs(controller_inputs)
