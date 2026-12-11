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

    from kits.common.state_machine import Controller

I = TypeVar("I")


@runtime_checkable
class InputDevice(Protocol[I]):
    """An operator device that produces a controller's inputs.

    ``I`` is what :meth:`poll` returns: the controller's input or, for a
    device that drives several controllers, a tuple with one input (or
    ``None``) per controller.

    :meth:`attach` runs once, before anything starts. :meth:`start`,
    :meth:`poll`, :meth:`flush` and :meth:`close` run on the main thread
    (see :func:`run`).

    The kits' devices subclass it: they then only need :meth:`poll`, and
    override the rest where they have something to do. Being a Protocol, a
    class with these methods also works with ``run`` without subclassing it.
    """

    #: Set when the operator asks to quit (e.g. a quit button); ``run`` then stops.
    quit_requested: bool = False

    def attach(self, controllers: Controller[Any, Any] | Sequence[Controller[Any, Any]]) -> None:
        """Given what ``run`` was given (a controller, or a sequence of them), add the handlers the device needs to show their state (labels, force feedback)."""

    def start(self) -> None:
        """Start anything the device runs in the background. Called before the controllers start."""

    def poll(self) -> I | None:
        """The next input sample, or ``None`` if none arrived (the controllers' input timeouts count those).

        Waits up to about 0.1 s, which paces the main loop. Must be the only
        code that reads the device's inputs: some devices consume button
        events when read.
        """
        raise NotImplementedError

    def flush(self) -> None:
        """Send anything the controllers' handlers asked to show on the device. Called after every ``poll``."""

    def close(self) -> None:
        """Leave the device safe and stop its background work. Called last, also after an error."""


def as_controller_list(controllers: Controller[Any, Any] | Sequence[Controller[Any, Any]]) -> list[Controller[Any, Any]]:
    """What ``run`` (and so ``attach``) is given, one controller or a sequence of them, as a list."""
    return list(controllers) if isinstance(controllers, Sequence) else [controllers]


def run(
    controllers: Controller[Any, Any] | Sequence[Controller[Any, Any]],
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
    group = as_controller_list(controllers)
    device.attach(controllers)
    started: list[Controller[Any, Any]] = []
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


def _feed(controllers: Controller[Any, Any] | Sequence[Controller[Any, Any]], group: list[Controller[Any, Any]], inputs: Any) -> None:
    if not isinstance(controllers, Sequence):
        group[0].receive_inputs(inputs)
        return
    if len(inputs) != len(group):
        raise ValueError(f"The device returned {len(inputs)} inputs for {len(group)} controllers")
    for controller, controller_inputs in zip(group, inputs, strict=True):
        if controller_inputs is not None:
            controller.receive_inputs(controller_inputs)


class DeviceGroup(InputDevice[tuple[Any, ...]]):
    """Several input devices as one, for :func:`run`, e.g. one Mobile IO for a base and another for an arm::

        run([base_control, arm_control], DeviceGroup((base_device, 1), arm_device))

    The devices drive the controllers in order, each as if :func:`run` gave it
    its own share:

    * a device on its own drives one controller, as in ``run(controller, device)``:
      it is attached to that controller and returns its input;
    * ``(device, count)`` drives the next ``count`` controllers, as in
      ``run([...], device)``: it is attached to the list and returns a tuple
      with one input per controller, even for a count of 1 (e.g. a
      ``TreadyMobileIO``).

    ``poll`` polls each device in turn, so give all but the first a poll
    timeout of 0. Quit on any device ends ``run``.

    :param required: A device without which no controller gets inputs: while it
        returns no sample, neither does the group, so every controller's input
        timeout holds it. The other devices are still polled, so a button
        press on them isn't saved up for later.
    """

    def __init__(self, *devices: InputDevice[Any] | tuple[InputDevice[Any], int], required: InputDevice[Any] | None = None):
        # count None: one controller, given and returning a single input
        self.devices: list[tuple[InputDevice[Any], int | None]] = [
            entry if isinstance(entry, tuple) else (entry, None) for entry in devices
        ]
        if required is not None and all(device is not required for device, _ in self.devices):
            raise ValueError("required must be one of the group's devices")
        self.required = required

    @property
    def quit_requested(self) -> bool:
        return any(device.quit_requested for device, _ in self.devices)

    def attach(self, controllers: Sequence[Controller[Any, Any]]) -> None:
        start = 0
        for device, count in self.devices:
            if count is None:
                device.attach(controllers[start])
                start += 1
            else:
                device.attach(controllers[start : start + count])
                start += count

    def start(self) -> None:
        for device, _ in self.devices:
            device.start()

    def poll(self) -> tuple[Any, ...] | None:
        inputs: list[Any] = []
        required_missing = False
        for device, count in self.devices:
            sample = device.poll()
            if sample is None and device is self.required:
                required_missing = True
            if count is None:
                inputs.append(sample)
            elif sample is None:
                inputs.extend((None,) * count)
            elif len(sample) != count:
                raise ValueError(f"{type(device).__name__} returned {len(sample)} inputs for {count} controllers")
            else:
                inputs.extend(sample)
        if required_missing or all(sample is None for sample in inputs):
            return None
        return tuple(inputs)

    def flush(self) -> None:
        for device, _ in self.devices:
            device.flush()

    def close(self) -> None:
        """Close every device, even if one fails, then raise the first failure."""
        error: BaseException | None = None
        for device, _ in self.devices:
            try:
                device.close()
            except Exception as e:  # noqa: BLE001 - the other devices must still be left safe
                error = error or e
        if error is not None:
            raise error
