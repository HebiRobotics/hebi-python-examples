"""Daisy, the HEBI X-Series hexapod, driven from a Mobile IO.

    python -m kits.daisy.daisy daisy.cfg.yaml

The config is a path, or a file name in kits/daisy/resources.
"""

from __future__ import annotations

import threading
from math import isfinite
from pathlib import Path
from typing import TYPE_CHECKING

from kits.common.config import add_config_argument, config_arg_parser, load_config

from .components.configuration import HexapodConfig, Parameters
from .components.hexapod import Hexapod

if TYPE_CHECKING:
    import argparse
    from collections.abc import Sequence

CONFIG_DIR = Path(__file__).parent / "resources"


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = config_arg_parser("Daisy hexapod, driven from a Mobile IO", CONFIG_DIR)
    add_config_argument(parser, "config", "Daisy config, e.g. daisy.cfg.yaml")
    parser.add_argument(
        "--imitation", action="store_true", help="Use the imitation group API to not connect to physical modules on the network."
    )
    parser.add_argument(
        "--mobile-io-frequency", type=float, default=200.0, dest="mobile_io_freq", help="Feedback frequency of the Mobile IO."
    )
    parser.add_argument("--mobile-io-family", help="The Mobile IO app family. Default: Daisy's family.")
    parser.add_argument("--mobile-io-name", default="mobileIO", help="The Mobile IO app name. Default: mobileIO.")
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None):
    args = parse_args(argv)
    cfg = load_config(args.config, CONFIG_DIR)
    daisy_config = HexapodConfig(cfg, args.imitation)

    if args.mobile_io_freq < 1.0 or not isfinite(args.mobile_io_freq):
        print(f"ignoring specified Mobile IO feedback frequency {args.mobile_io_freq}. Defaulting to 200Hz.")
        args.mobile_io_freq = 200.0
    daisy_config.select_controller_by_mobile_io(args.mobile_io_family or daisy_config.family, args.mobile_io_name, args.mobile_io_freq)

    daisy = Hexapod(config=daisy_config, params=Parameters(cfg))
    stopped = threading.Event()
    daisy.add_on_stop_callback(lambda *_: stopped.set())
    daisy.start()

    # The Mobile IO has been found once `daisy.start()` returns
    if daisy.mobile_io is None:
        daisy.request_stop()
        raise RuntimeError("Could not initialize controller for Daisy.")

    while not stopped.wait(1.0):  # a timeout, so Ctrl+C gets through on every OS
        pass


if __name__ == "__main__":
    main()
