"""Turn a HEBI haptic arm's feedback into :class:`~kits.arms.pose_teleop.PoseInputs`.

Which handle button does what is set in the haptic device config::

    buttons:
      teleop: b1:hold         # track the handle while held (and the handle is floating)
      gripper: b2:toggle      # each press opens/closes the gripper
      home: b3:press
      clear_fault: b4:press   # clear an overtorque fault
      playback: b1:hold       # with the handle docked: replay the arm's playback file

Each binding is ``<button>:<event>``, with button ``b1``..``b4`` and event:

* ``press``: true for the one sample where the button goes down
* ``release``: true for the one sample where the button goes up
* ``hold``: true while the button is down
* ``toggle``: flips on every press

Every binding is optional; an unbound action never happens. ``teleop`` only
counts while the handle is floating and ``playback`` only while it is docked,
so the two can share a button. A ``quit`` binding ends the demo; without one,
Ctrl+C does.

The handle's analog axes (``a1``..``a5``, e.g. a joystick or a slider) are
read with :class:`HandleAxis`; what they drive is up to the demo.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np
from hebi.experimental import ButtonState

from kits.arms.pose_teleop import PoseInputs
from kits.common.utils import rotation_from_wxyz

if TYPE_CHECKING:
    from hebi.experimental import HapticArm, HapticHandleState

BUTTONS = ("b1", "b2", "b3", "b4")
EVENTS = ("press", "release", "hold", "toggle")
AXES = ("a1", "a2", "a3", "a4", "a5")


@dataclass(frozen=True)
class HandleAxis:
    """One spring-centred analog axis of the handle, ``"aN"``, or ``"-aN"`` to reverse it.

    The handle's analog pins read volts: ``center`` at rest, and ``center ± span``
    at the ends. Within ``deadzone`` (a fraction of ``span``) of the centre the
    axis reads 0, so a stick resting slightly off centre doesn't creep.
    """

    name: str
    sign: float = 1.0
    center: float = 2.5
    span: float = 2.5
    deadzone: float = 0.1

    def __post_init__(self):
        if self.span <= 0 or not 0 <= self.deadzone < 1:
            raise ValueError(f"Axis {self.name} needs span > 0 and 0 <= deadzone < 1, got span={self.span}, deadzone={self.deadzone}")

    @classmethod
    def from_config(cls, cfg: str, **calibration: float) -> HandleAxis:
        name = cfg.removeprefix("-")
        if name not in AXES:
            raise ValueError(f"Bad axis '{cfg}': expected one of {', '.join(AXES)}, optionally with a leading '-'")
        return cls(name, -1.0 if cfg.startswith("-") else 1.0, **calibration)

    def read(self, handle: HapticHandleState) -> float:
        """The axis in [-1, 1], 0 at rest; also 0 if it reports NaN (no such axis on this handle)."""
        volts = float(getattr(handle, self.name))
        if math.isnan(volts):
            return 0.0
        value = max(-1.0, min(1.0, (volts - self.center) / self.span))
        # Rescaled past the deadzone, so the value starts from 0 at its edge
        magnitude = max(0.0, abs(value) - self.deadzone) / (1.0 - self.deadzone)
        return self.sign * math.copysign(magnitude, value)


@dataclass
class Binding:
    button: str
    event: str
    _toggled: bool = field(default=False, init=False)

    @classmethod
    def from_config(cls, cfg: str) -> Binding:
        button, _, event = cfg.partition(":")
        if button not in BUTTONS or event not in EVENTS:
            raise ValueError(f"Bad button binding '{cfg}': expected <{'|'.join(BUTTONS)}>:<{'|'.join(EVENTS)}>")
        return cls(button, event)

    def update(self, handle: HapticHandleState) -> bool:
        """Whether the binding is active for this sample. Call exactly once per sample."""
        state: ButtonState = getattr(handle, self.button)
        if self.event == "press":
            return state is ButtonState.PRESS
        if self.event == "release":
            return state is ButtonState.RELEASE
        if self.event == "hold":
            return bool(state)  # PRESS or DOWN
        # toggle
        if state is ButtonState.PRESS:
            self._toggled = not self._toggled
        return self._toggled

    def reset(self):
        """Turn a ``toggle`` binding off, so the next press turns it on. No effect on other events."""
        self._toggled = False


@dataclass
class HapticBindings:
    teleop: Binding | None = None
    gripper: Binding | None = None
    home: Binding | None = None
    clear_fault: Binding | None = None
    playback: Binding | None = None
    quit: Binding | None = None

    @classmethod
    def from_config(cls, buttons: dict[str, str] | None) -> HapticBindings:
        buttons = dict(buttons or {})
        unknown = set(buttons) - {"teleop", "gripper", "home", "clear_fault", "playback", "quit"}
        if unknown:
            raise ValueError(f"Unknown button actions in haptic config: {sorted(unknown)}")
        return cls(**{action: Binding.from_config(cfg) for action, cfg in buttons.items()})


class HapticInputReader:
    """Reads one :class:`~kits.arms.pose_teleop.PoseInputs` sample per call from a running ``HapticArm``.

    Only this reader may call ``haptic.get_handle_state()``: each call consumes
    the button press/release events. ``quit_requested`` is set once the ``quit``
    binding is active. ``handle`` is the handle state of the last sample read
    (``None`` before the first), for code that also needs its axes.
    """

    def __init__(self, haptic: HapticArm, bindings: HapticBindings):
        self.haptic = haptic
        self.bindings = bindings
        self._last_receive_us = 0
        self.quit_requested = False
        self.handle: HapticHandleState | None = None

    def read(self) -> PoseInputs | None:
        """The next sample, or ``None`` if the haptic hasn't sent new feedback since the last call."""
        receive_us = self.haptic.fbk[0].receive_time  # μs (one module: an int, unlike GroupFeedback.receive_time)
        if receive_us == 0 or receive_us == self._last_receive_us:
            return None
        self._last_receive_us = receive_us

        handle = self.handle = self.haptic.get_handle_state()
        b = self.bindings

        def active(binding: Binding | None) -> bool:
            return binding is not None and binding.update(handle)

        # Track only while the teleop binding is active and the handle is floating (held, not docked)
        floating = bool(handle.floating)
        tracking = active(b.teleop) and floating
        # Demo playback only with the handle docked, so picking the handle up stops it
        playback = active(b.playback) and not floating
        if active(b.quit):
            self.quit_requested = True

        gripper_toggle = False
        gripper_closed: bool | None = None
        if b.gripper is not None:
            if b.gripper.event in ("press", "release"):
                gripper_toggle = active(b.gripper)  # one press, one toggle
            else:
                gripper_closed = active(b.gripper)  # hold or toggle: the wanted state

        return PoseInputs(
            xyz=np.array(self.haptic.position, dtype=np.float64),
            rot=rotation_from_wxyz(self.haptic.orientation),
            active=tracking,
            gripper_closed=gripper_closed,
            gripper_toggle=gripper_toggle,
            home=active(b.home),
            clear_fault=active(b.clear_fault),
            playback=playback,
        )
