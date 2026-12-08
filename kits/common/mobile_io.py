"""Mobile IO helpers shared by the kit demos."""

from __future__ import annotations

import sys
from time import sleep
from typing import TYPE_CHECKING

from hebi.util import create_mobile_io

if TYPE_CHECKING:
    import hebi
    from hebi._internal.mobile_io import MobileIO


def wait_for_mobile_io(lookup: hebi.Lookup, family: str, name: str = "mobileIO", reset_every: int = 10) -> MobileIO:
    """Wait until the Mobile IO ``family``/``name`` is found, and return it.

    Resets the lookup every ``reset_every`` tries, in case it missed the
    device. Ctrl+C exits the program, since nothing has started yet.
    """
    print("Looking for mobileIO device...")
    tries = 0
    while (m := create_mobile_io(lookup, family, name)) is None:
        try:
            print("Waiting for mobileIO device to come online...")
            tries += 1
            if tries % reset_every == 0:
                lookup.reset()
            sleep(1)
        except KeyboardInterrupt:
            sys.exit()
    print("mobileIO device found.")
    return m
