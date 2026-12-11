#!/usr/bin/env python3
"""Pan/tilt camera mast driven from a Mobile IO.

    python -m kits.camera.pan_tilt_mast pan_tilt_mast.cfg.yaml

The config gives the mast modules and hrdf, and ``camera_family`` in user_data.
"""

from __future__ import annotations

import time
import typing
from dataclasses import dataclass
from pathlib import Path

import hebi
import numpy as np
from hebi.arm import GroupManager

from kits.common.config import add_config_argument, config_arg_parser, load_config, required_user_data
from kits.common.input_device import run
from kits.common.mobile_io import MobileIODevice, wait_for_mobile_io
from kits.common.state_machine import (
    CancelGoalFaultState,
    Controller,
    ControllerState,
    HoldExitState,
    ReadyStartupState,
    wait_for_group,
)
from kits.common.utils import rotation_from_wxyz

from .camera import HebiCamera

if typing.TYPE_CHECKING:
    from collections.abc import Sequence

    from hebi._internal.group import Group
    from hebi._internal.mobile_io import MobileIO
    from hebi.robot_model import RobotModel


class CameraMast(GroupManager):
    def __init__(self, pan_tilt_group: Group, hrdf: RobotModel | str):
        super().__init__(time.time, pan_tilt_group)

        if isinstance(hrdf, str):
            self.robot_model = hebi.robot_model.import_from_hrdf(hrdf)
        else:
            self.robot_model = hrdf

        self.output_frame = np.empty((4, 4), dtype=np.float64)

    @classmethod
    def from_config(cls, cfg: hebi.config.HebiConfig, lookup: hebi.Lookup) -> CameraMast:
        """Wait for the mast modules named in ``cfg`` and load its hrdf."""
        assert cfg.hrdf is not None, "mast config needs an hrdf"
        return cls(wait_for_group(lookup, cfg.families, cfg.names), cfg.hrdf)

    def _inner_update(self, t: float) -> bool:
        res = super()._inner_update(t)

        # Skip the frame update until the IMU reports a valid orientation (NaN before then)
        rotation = rotation_from_wxyz(self.last_feedback[0].orientation)
        if not np.any(np.isnan(rotation)):
            base_frame = np.eye(4)
            base_frame[:3, :3] = rotation
            self.robot_model.base_frame = base_frame
            self.robot_model.get_end_effector(self.last_feedback.position, output=self.output_frame)
        return res

    def set_velocity(self, duration: float, velocity: Sequence[float]):
        g = hebi.Goal(2).add_waypoint(duration, np.full(2, np.nan), velocity)
        self.set_goal(g)

    def set_position(self, duration: float, position: Sequence[float]):
        g = hebi.Goal(2).add_waypoint(duration, position)
        self.set_goal(g)


@dataclass
class MastInputs:
    """Mast inputs: pan and tilt rates, home, zoom and light. A camera setting of None leaves it as it is."""

    v_pan: float
    v_tilt: float
    home: bool
    zoom: float | None
    light_enable: bool | None
    light_pwm: float | None

    @staticmethod
    def idle() -> MastInputs:
        """No pan, tilt or homing, and the zoom and light left as they are, so they don't flicker while a layout is
        being sent."""
        return MastInputs(v_pan=0.0, v_tilt=0.0, home=False, zoom=None, light_enable=None, light_pwm=None)


@dataclass(eq=False)
class CameraMastHomingState(ControllerState["MastController"]):
    HOMING_TIME = 3.0  # s

    def on_enter(self, from_state, **kwargs):
        self.controller.mast.set_position(self.HOMING_TIME, self.controller.home_position)

    def update(self, t_now, **kwargs):
        if self.controller.mast.at_goal:
            return CameraMastTeleopState(self.controller)
        return None


@dataclass(eq=False)
class CameraMastTeleopState(ControllerState["MastController"]):
    PAN_SCALING = 0.5
    TILT_SCALING = 0.5
    RAMP_TIME = 0.25  # s

    def on_enter(self, from_state, **kwargs):
        self.controller.hold_position()

    def receive_inputs(self, t_now: float, inputs: MastInputs, **kwargs):
        self.controller.set_camera(inputs.zoom, inputs.light_enable, inputs.light_pwm)
        if self.has_request:
            return

        if inputs.home:
            self.request(CameraMastHomingState(self.controller))
        else:
            v_pan = inputs.v_pan * self.PAN_SCALING
            v_tilt = inputs.v_tilt * self.TILT_SCALING
            self.controller.mast.set_velocity(self.RAMP_TIME, [v_pan, v_tilt])


class MastController(Controller[CameraMast, MastInputs]):
    """Pan/tilt mast with a camera. Mobile IO disconnects hold position.

    Teleop is the ready state: the mast holds where it is on startup, and
    homing or a disconnect or M-stop resumes in Teleop.

    ``camera`` is a ``HebiCamera`` or anything with the same methods.
    ``start()`` starts both the mast's and the camera's threads; ``stop()``
    stops both.
    """

    def __init__(
        self,
        mast: CameraMast,
        camera: HebiCamera,
        home_position: Sequence[float],
        starting_state: type[ControllerState] = ReadyStartupState,
        fault_state: type[ControllerState] = CancelGoalFaultState,
        exit_state: type[ControllerState] = HoldExitState,
        *,
        name: str = "Mast",
        input_timeout: float | None = 1.0,
    ):
        super().__init__(
            mast,
            starting_state,
            fault_state,
            exit_state,
            input_timeout=input_timeout,
            ready_state=CameraMastTeleopState,
            name=name,
        )
        self.camera = camera
        self.home_position = np.asarray(home_position, dtype=np.float64)

    @property
    def mast(self) -> CameraMast:
        return self.manager

    def set_camera(self, zoom: float | None, light_enable: bool | None, light_pwm: float | None):
        """Set the camera's zoom and light; None leaves that setting as it is."""
        # The camera's own thread sends pending_command; don't write it mid-send.
        with self.camera.lock:
            if zoom is not None:
                self.camera.zoom_level = zoom
            if light_enable is not None:
                self.camera.light_enable = light_enable
            if light_pwm is not None:
                self.camera.light_pwm = light_pwm

    def start(self):
        if not self.camera.running:
            self.camera.start()
        try:
            super().start()
        except Exception:
            self.camera.stop()
            raise

    def stop(self):
        super().stop()
        if self.camera.running:
            self.camera.stop()


def create_mast_controller(cfg: hebi.config.HebiConfig, lookup: hebi.Lookup) -> MastController:
    """Find the mast and its camera. ``cfg.user_data`` gives ``camera_family`` and ``home_position``. Starts nothing."""
    mast = CameraMast.from_config(cfg, lookup)
    camera = HebiCamera.from_family(required_user_data(cfg, "camera_family"), lookup)
    return MastController(mast, camera, required_user_data(cfg, "home_position"))


QUIT_BUTTON = 8


def parse_mobile_feedback(m: MobileIO) -> MastInputs:
    """The mast inputs from a Mobile IO sample (the controls of ``CameraMastControl.json``)."""
    # Update Camera zoom/lights
    zoom = 1 + (m.get_axis_state(3) + 1.0) / 2.0
    light = (m.get_axis_state(4) + 1.0) / 2.0
    light_en = m.get_button_state(2)

    pan = -1.0 * m.get_axis_state(1)
    tilt = m.get_axis_state(2)

    return MastInputs(pan, tilt, m.get_button_state(1), zoom, light_en, light)


if __name__ == "__main__":
    config_dir = Path(__file__).absolute().parent / 'config'
    parser = config_arg_parser("Pan/tilt camera mast driven from a Mobile IO", config_dir)
    add_config_argument(parser, "config", "Mast config, e.g. pan_tilt_mast.cfg.yaml")
    args = parser.parse_args()
    cfg = load_config(args.config, config_dir)
    family = cfg.families[0]
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    mast_control = create_mast_controller(cfg, lookup)
    camera = mast_control.camera
    camera.set_overlay_text('HEBI Mast Control Demo')

    m = wait_for_mobile_io(lookup, family)
    layout = config_dir / 'layouts' / 'CameraMastControl.json'
    try:
        run(mast_control, MobileIODevice(m, layout, parse_mobile_feedback, quit_button=QUIT_BUTTON))
    finally:
        camera.clear_overlay_text()
