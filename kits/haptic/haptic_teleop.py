"""Control an arm's end effector with a HEBI haptic arm, and feel what it touches.

    python -m kits.arms.pose_teleop_demo A-2580-06G.cfg.yaml --haptic haptic.cfg.yaml [--workspace workspace_example.yaml]

``kits/arms/pose_teleop_demo.py`` is the entry point for every pose device.
This module holds the haptic's parts: ``HapticPoseDevice``,
``open_haptic_device`` and ``create_arm_controller``.

Uses the same states as the Mobile IO AR demo (``kits/arms/pose_teleop.py``):
the arm holds where it is on startup and only moves on user input. Hold the
teleop button (see the ``buttons`` section of the haptic config) with the
handle floating to make the arm follow the handle; let go to stop. Handle
motion is measured in the haptic's base frame (``base_frame_mapping``).

While tracking, the handle renders a force made of:

* a spring on the arm's tracking error (``ffbk_stiffness_N_per_m`` in the
  haptic config);
* the workspace limits (``--workspace``): the arm stops at the boundary and the
  handle is pushed back inside;
* springs pushing the handle out of the workspace's obstacles.

Optional haptic config settings: ``ffbk_stiffness_N_per_m`` (default 100),
``teleop_frequency`` (Hz, how often the handle is read, default 100), and a
``quit`` button binding.

Optional arm config settings:

* ``user_data``: ``teleop_trajectory_duration`` (s, default 0.25).
* ``gains: impedance:`` together with an ``ImpedanceController`` plugin: those
  gains and the plugin are used while tracking, and ``gains: default:`` otherwise
  (handled by ``pose_teleop.py``, as for every pose teleop arm).
* An ``OvertorqueFaultMonitor`` plugin: when it trips, the arm holds (LEDs
  yellow) until the ``clear_fault`` or ``home`` button is pressed (handled by
  ``pose_teleop.py``, as for every pose teleop arm).
* ``user_data: playback_file``, a waypoint trajectory file (``.wtf``, relative
  to the arm config): with the handle docked, holding the ``playback`` button
  loops the arm through it (demo mode). Picking up the handle stops it. See
  ``kits/arms/config/A-2580-06G.playback_example.wtf``.
"""

from __future__ import annotations

from pathlib import Path
from time import sleep
from typing import TYPE_CHECKING, Any

import hebi
import yaml
from hebi.experimental import HapticArm

from kits.arms.pose_teleop import PoseInputs, PoseTeleopController, PoseTeleopState, base_frame_mapping, home_elbow_seed
from kits.common.input_device import InputDevice

from .force_feedback import HapticForceFeedback, PositionErrorForce, stop_haptic
from .haptic_input import HapticBindings, HapticInputReader

if TYPE_CHECKING:
    from hebi.arm import Arm, Gripper
    from hebi.experimental import HapticHandleState

CONFIG_DIR = Path(__file__).absolute().parent / "config"
# Seconds: how quickly the arm follows the handle
TRAJ_DURATION = 0.25


def create_arm_controller(arm: Arm, cfg: hebi.config.HebiConfig, gripper: Gripper | None = None, **kwargs: Any) -> PoseTeleopController:
    """The pose teleop controller for a haptic arm, from the arm config.

    Haptic defaults, each overridable by keyword: handle motion measured in
    the haptic's base frame (``base_frame_mapping``), IK that keeps the elbow
    up (``home_elbow_seed``), and 0.25 s trajectories unless the config sets a
    trajectory duration. Other keywords
    (e.g. ``workspace_limits``) go to ``PoseTeleopController.from_config``.
    """
    kwargs.setdefault("mapping", base_frame_mapping)
    kwargs.setdefault("ik_seed", home_elbow_seed)
    kwargs.setdefault("default_traj_duration", TRAJ_DURATION)
    return PoseTeleopController.from_config(arm, cfg, gripper, **kwargs)


def create_force_feedback(haptic: HapticArm, stiffness: float = 100.0, obstacles=()) -> HapticForceFeedback:
    """Force feedback with a tracking-error spring of ``stiffness`` (N/m) and springs out of ``obstacles``."""
    return HapticForceFeedback(haptic, PositionErrorForce(stiffness=stiffness), obstacles)


class HapticPoseDevice(InputDevice[PoseInputs]):
    """A HEBI haptic arm as the input device for a pose teleop controller (see ``create_arm_controller``).

    Reads the handle pose and buttons (``HapticInputReader``) every ``period``
    seconds, and renders ``force_feedback`` while the arm tracks the handle.
    A ``quit`` binding, if the config has one, ends ``run``; so does Ctrl+C.
    A ``teleop`` binding that toggles is turned off whenever the arm leaves
    teleop (home, fault, dropout, docking), so the next press always starts it.
    The force is sent by the controller's update handler, so there is nothing to flush.
    """

    def __init__(self, haptic: HapticArm, bindings: HapticBindings, force_feedback: HapticForceFeedback, period: float = 0.01):
        self.haptic = haptic
        self.reader = HapticInputReader(haptic, bindings)
        self.force_feedback = force_feedback
        self.period = period

    @property
    def quit_requested(self) -> bool:
        return self.reader.quit_requested

    @property
    def handle(self) -> HapticHandleState | None:
        """The handle state of the last sample ``poll`` read (``None`` before the first), e.g. for its axes."""
        return self.reader.handle

    def attach(self, controller: PoseTeleopController):
        self.force_feedback.attach(controller)
        controller.add_transition_handler(self._on_transition)

    def _on_transition(self, controller: PoseTeleopController, new_state):
        if not isinstance(new_state, PoseTeleopState) and self.reader.bindings.teleop is not None:
            self.reader.bindings.teleop.reset()

    def start(self):
        self.haptic.start()

    def poll(self) -> PoseInputs | None:
        sleep(self.period)
        return self.reader.read()

    def close(self):
        stop_haptic(self.haptic)


def open_haptic_device(haptic_config: Path, lookup: hebi.Lookup, obstacles=()) -> HapticPoseDevice:
    """Find the haptic arm a haptic config names (see ``config/haptic.cfg.yaml``) and make it a pose device.

    The config's ``buttons`` are its bindings. The handle is read at its
    ``teleop_frequency`` (Hz, default 100), and the force feedback uses its
    ``ffbk_stiffness_N_per_m`` (default 100) and ``obstacles``.
    """
    cfg = yaml.safe_load(haptic_config.read_text()) or {}
    bindings = HapticBindings.from_config(cfg.get("buttons"))
    period = 1.0 / float(cfg.get("teleop_frequency", 100.0))
    stiffness = float(cfg.get("ffbk_stiffness_N_per_m", 100.0))
    print(f"Looking for haptic arm {cfg.get('family')}/{cfg.get('name')}...")
    haptic = HapticArm.from_config(haptic_config, lookup)
    return HapticPoseDevice(haptic, bindings, create_force_feedback(haptic, stiffness, obstacles), period=period)
