"""Shared setup for the Tready / Treadward demos.

A demo is: one Mobile IO, a ``TreadyMobileIO`` whose parsers turn each
Mobile IO sample into one input per controller, and a list of controllers
(the base first), run by ``kits.common.input_device.run``. Typical use::

    args = parse_args("My demo", arm_config="Arm config")
    cfg = load_config(args.base_config)
    arm_cfg = load_config(args.arm_config)
    lookup = hebi.Lookup()

    # 1. Find all hardware before anything starts moving.
    m = wait_for_mobile_io(lookup, cfg.families[0])
    base_control = create_base_controller(cfg, lookup)
    ...

    # 2. Wire up the UI, then 3. start and run. Quit works on every layout. The device sends no inputs until the first
    # layout is confirmed. After that, while the parsers mustn't run (a new layout is unconfirmed), it sends inputs that
    # cause no motion: other_idle_inputs for the controllers after the base.
    device = TreadyMobileIO(m, {...}, quit_button=8, other_idle_inputs=(...))
    run([base_control, ...], device, log_dir=log_dir(args))
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import TYPE_CHECKING

import hebi

from kits.common.config import add_config_argument, add_log_argument, config_arg_parser
from kits.common.config import load_config as common_load_config
from kits.common.config import log_dir as common_log_dir
from kits.common.mobile_io import LayoutConfig

from .treaded_base_core import (
    TreadedBase,
    TreadedBaseController,
    TreadyEStopState,
    TreadyExitState,
    TreadyInitialState,
    TreadyStartupState,
    TreadyTeleopState,
)
from .tready_mobile_io import TreadyMobileIO, drive_inputs, startup_inputs, with_payloads

if TYPE_CHECKING:
    from collections.abc import Sequence

    from hebi._internal.lookup import Lookup
    from hebi._internal.mobile_io import MobileIO

KITS_DIR = Path(__file__).absolute().parent.parent
CONFIG_DIR = KITS_DIR / "tready" / "config"
LAYOUT_DIR = CONFIG_DIR / "layouts"
LOG_DIR = KITS_DIR / "tready" / "logs"
# Config file names on the command line are looked up here, in order
CONFIG_DIRS = (CONFIG_DIR, KITS_DIR / "arms" / "config", KITS_DIR / "camera" / "config")


def demo_arg_parser(description: str, **systems: str) -> argparse.ArgumentParser:
    """Parser for a demo combining systems: ``BASE_CONFIG``, then one config per extra system, then ``--no-log``.

    ``systems`` maps each extra system's argument name to its help text, e.g.
    ``arm_config="Arm config, e.g. tready-arm-A-2240-06G.cfg.yaml"``.
    Add options (e.g. optional systems) to the returned parser before parsing.
    """
    parser = config_arg_parser(description, *CONFIG_DIRS)
    add_config_argument(parser, "base_config", "Treaded base config, e.g. tready.cfg.yaml or treadward.cfg.yaml")
    for name, help in systems.items():
        add_config_argument(parser, name, help)
    add_log_argument(parser, LOG_DIR)
    return parser


def parse_args(description: str, argv: Sequence[str] | None = None, **systems: str) -> argparse.Namespace:
    """``demo_arg_parser(description, **systems).parse_args(argv)``."""
    return demo_arg_parser(description, **systems).parse_args(argv)


def load_config(name: str | Path) -> hebi.config.HebiConfig:
    """Load a config by path, or by file name from ``CONFIG_DIRS``."""
    return common_load_config(name, *CONFIG_DIRS)


def log_dir(args: argparse.Namespace) -> Path | None:
    """Where ``run`` writes the controllers' HEBI logs: ``LOG_DIR``, or nowhere with ``--no-log``."""
    return common_log_dir(args, LOG_DIR)


def create_base_controller(cfg: hebi.config.HebiConfig, lookup: Lookup) -> TreadedBaseController:
    """Find the base modules and build its controller with the standard states. Does not start it."""
    base = TreadedBase.from_config(cfg, lookup)
    assert cfg.user_data is not None
    return TreadedBaseController(
        base,
        TreadyInitialState,
        TreadyEStopState,
        TreadyExitState,
        max_base_speed=cfg.user_data["max_base_speed"],
        name="Base",
    )


def drive_mobile_io(m: MobileIO, quit_button: int = 8) -> TreadyMobileIO:
    """The Mobile IO for a base with no payload on it: the startup layout, then the drive layout.

    It drives the base alone, and returns a 1-tuple like every ``TreadyMobileIO``: in a
    :class:`~kits.common.input_device.DeviceGroup`, give it as ``(device, 1)``.
    """
    return TreadyMobileIO(
        m,
        {
            TreadyStartupState: LayoutConfig(LAYOUT_DIR / "TreadwardStartupController.json", with_payloads(startup_inputs)),
            TreadyTeleopState: LayoutConfig(LAYOUT_DIR / "TreadwardDriveController.json", with_payloads(drive_inputs)),
        },
        quit_button=quit_button,
    )
