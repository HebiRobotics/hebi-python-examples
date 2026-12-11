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


def rotation_x(angle: float, output: NDArray[np.float64] | None = None) -> NDArray[np.float64]:
    """Rotation matrix about x by ``angle`` (rad), written into ``output`` if given."""
    c, s = np.cos(angle), np.sin(angle)
    return _fill(output, [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rotation_y(angle: float, output: NDArray[np.float64] | None = None) -> NDArray[np.float64]:
    """Rotation matrix about y by ``angle`` (rad), written into ``output`` if given."""
    c, s = np.cos(angle), np.sin(angle)
    return _fill(output, [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rotation_z(angle: float, output: NDArray[np.float64] | None = None) -> NDArray[np.float64]:
    """Rotation matrix about z by ``angle`` (rad), written into ``output`` if given."""
    c, s = np.cos(angle), np.sin(angle)
    return _fill(output, [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _fill(output: NDArray[np.float64] | None, values) -> NDArray[np.float64]:
    if output is None:
        return np.array(values, dtype=np.float64)
    output[:] = values
    return output


def roll_pitch_yaw(rotation: ArrayLike, output: NDArray[np.float64] | None = None) -> NDArray[np.float64]:
    """Roll, pitch and yaw (rad) of a rotation matrix: ``rotation = Rz(yaw) @ Ry(pitch) @ Rx(roll)``.

    All NaN at gimbal lock (pitch of ±90°), where roll and yaw aren't separable. Written into ``output`` if given.
    """
    r = np.asarray(rotation)
    if output is None:
        output = np.empty(3, dtype=np.float64)
    sy = np.hypot(r[0, 0], r[1, 0])
    if sy < 1e-6:
        output[:] = np.nan
    else:
        output[:] = np.arctan2(r[2, 1], r[2, 2]), np.arctan2(-r[2, 0], sy), np.arctan2(r[1, 0], r[0, 0])
    return output


def timestamped_log_name(prefix: str) -> str:
    """``"<prefix>_YYYY-MM-DD_HH-MM-SS"``: no ``:``, so it's valid on every OS."""
    return f"{prefix}_{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}"
