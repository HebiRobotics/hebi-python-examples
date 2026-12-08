"""Small helpers that any kit can use and that know nothing about a particular demo."""

from __future__ import annotations

import datetime
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from numpy.typing import ArrayLike, NDArray


def rotation_from_wxyz(wxyz: ArrayLike) -> NDArray[np.float64]:
    """Rotation matrix from a quaternion in HEBI's order (w, x, y, z).

    The quaternion doesn't need to be normalized. Returns an all-NaN matrix if it
    isn't a valid rotation (NaN, or zero length), so a missing orientation gives
    a NaN pose that callers skip rather than an exception or a made-up identity.
    Done by hand instead of with scipy: ``Rotation.from_quat(scalar_first=...)``
    needs scipy >= 1.14.
    """
    q = np.asarray(wxyz, dtype=np.float64)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-6:
        return np.full((3, 3), np.nan)
    w, x, y, z = q / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def timestamped_log_name(prefix: str) -> str:
    """``"<prefix>_YYYY-MM-DD_HH-MM-SS"``: no ``:``, so it's valid on every OS."""
    return f"{prefix}_{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}"
