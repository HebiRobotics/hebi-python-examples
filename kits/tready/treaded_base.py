"""Drive a Tready / Treadward base with a Mobile IO.

Run as ``python -m kits.tready.treaded_base BASE_CONFIG``. The base, its controller and its states are in
:mod:`kits.tready.treaded_base_core`.
"""

from __future__ import annotations

import hebi

from kits.common.input_device import run
from kits.common.mobile_io import wait_for_mobile_io

from .demo_runner import (
    create_base_controller,
    drive_mobile_io,
    load_config,
    log_dir,
    parse_args,
)


def main(argv=None):
    args = parse_args("Drive a Tready / Treadward base with a Mobile IO", argv)
    cfg = load_config(args.base_config)
    lookup = hebi.Lookup()

    # Find all hardware before anything starts moving
    m = wait_for_mobile_io(lookup, cfg.families[0])
    base_control = create_base_controller(cfg, lookup)

    run([base_control], drive_mobile_io(m), log_dir=log_dir(args))


if __name__ == "__main__":
    main()
