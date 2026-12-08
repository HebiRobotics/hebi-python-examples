"""Gains helpers shared by the kit demos."""

from __future__ import annotations

from time import sleep
from typing import TYPE_CHECKING

import hebi

if TYPE_CHECKING:
    from pathlib import Path

    from hebi._internal.group import Group


def load_gains(group: Group, gains_file: str | Path, sends: int = 3) -> None:
    """Send the gains in ``gains_file`` to every module in ``group``.

    Sent ``sends`` times, 0.1 s apart, instead of waiting for an
    acknowledgement. A missing or bad gains file only prints a warning, so a
    demo still runs on the modules' current gains.
    """
    gains_command = hebi.GroupCommand(group.size)
    sleep(0.1)

    try:
        gains_command.read_gains(str(gains_file))
    except Exception as e:  # noqa: BLE001 - a missing or bad gains file only warns
        print(f"Warning - Could not load gains: {e}")
        return

    for _ in range(sends):
        group.send_command(gains_command)
        sleep(0.1)
