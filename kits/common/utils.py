"""Small helpers that any kit can use and that know nothing about a particular demo."""

from __future__ import annotations

import datetime


def timestamped_log_name(prefix: str) -> str:
    """``"<prefix>_YYYY-MM-DD_HH-MM-SS"``: no ``:``, so it's valid on every OS."""
    return f"{prefix}_{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}"
