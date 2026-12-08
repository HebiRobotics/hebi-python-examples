"""Signed distance functions (SDFs) for haptic workspace limits and obstacles.

Each shape returns ``(distance, direction)`` for a point: the distance to its
surface (negative inside) and the outward direction there. A workspace file
(YAML) lists a ``limits`` shape, which the arm's target is kept inside, and
``obstacles`` felt as springs, e.g. ``kits/haptic/config/workspace_example.yaml``.
Shapes: ``box`` (``center``, ``size`` half-extents), ``sphere`` (``center``,
``radius``), and ``union``/``intersection``/``subtraction`` of two
``children``. Any shape may set ``stiffness`` (N/m), ``damping`` (N s/m) and
``offset`` (m).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

if TYPE_CHECKING:
    from numpy.typing import NDArray


def parse_geometry(g: dict):
    stiffness = float(g.get('stiffness', 0.0))
    damping = float(g.get('damping', 0.0))
    offset = float(g.get('offset', 0.0))

    match g['type']:
        case 'box':
            center = np.array(g['center'], dtype=np.float64)
            bounds = np.array(g['size'], dtype=np.float64)
            ret = Box(bounds, translation=center, offset=offset, stiffness=stiffness, damping=damping)

        case 'sphere':
            center = np.array(g['center'], dtype=np.float64)
            radius = float(g['radius'])
            ret = Sphere(radius, translation=center, offset=offset, stiffness=stiffness, damping=damping)

        case 'intersection':
            children = g['children']
            assert len(children) == 2
            ret = intersection(*[parse_geometry(c) for c in children])

        case 'subtraction':
            children = g['children']
            assert len(children) == 2
            ret = subtraction(*[parse_geometry(c) for c in children])

        case 'union':
            children = g['children']
            assert len(children) == 2
            ret = union(*[parse_geometry(c) for c in children])

        case _:
            ret = None

    if ret is not None and g['type'] in ('intersection', 'subtraction', 'union'):
        # The combined shape is the one the force is computed from
        ret.stiffness, ret.damping, ret.offset = stiffness, damping, offset
    return ret


def no_limits(point):
    """Workspace limits that are never reached."""
    return -np.inf, np.full(3, np.nan)


def load_workspace(workspace_cfg: str | None):
    """``(limits, obstacles)`` from a workspace file; no limits and no obstacles if ``workspace_cfg`` is ``None``."""
    empty_limits = no_limits

    if workspace_cfg is None:
        return empty_limits, []

    with open(workspace_cfg) as f:
        workspace = yaml.safe_load(f)

    if 'limits' in workspace:
        limits = parse_geometry(workspace['limits'])
        if limits is None:
            limits = empty_limits
    else:
        limits = empty_limits

    obstacles = []
    if 'obstacles' in workspace:
        for o in workspace['obstacles']:
            if (obstacle := parse_geometry(o)) is None:
                raise ValueError(f"Unknown obstacle type in {workspace_cfg}: {o.get('type')}")
            obstacles.append(obstacle)

    return limits, obstacles


# https://iquilezles.org/articles/distfunctions/


class SDF3D:
    def __init__(self, translation=(0.0, 0.0, 0.0), rotation: R | None = None, offset=0.0, stiffness=0.0, damping=0.0):
        self.translation = np.array(translation, dtype=np.float64)
        self.rotation = R.identity() if rotation is None else rotation
        self.offset = offset
        self.stiffness = stiffness
        self.damping = damping

    def __call__(self, point):
        return self.transformed_func(point)

    def transformed_func(self, point: NDArray[np.float64]):
        point = self.rotation.apply(point - self.translation)
        ret = self.func(point)
        return self.offset + ret[0], ret[1]

    def func(self, point: NDArray[np.float64]) -> tuple[float, NDArray[np.float64]]:
        raise NotImplementedError('Cannot evaluate generic SDF, no defined surface')


class Sphere(SDF3D):
    def __init__(self, radius: float, **kwargs):
        super().__init__(**kwargs)
        self.radius = radius

    def func(self, point):
        l = np.linalg.norm(point)
        if l == 0.0:  # at the center every direction is outward
            return -self.radius, np.array([0.0, 0.0, 1.0])
        return l - self.radius, point / l


class Box(SDF3D):
    def __init__(self, bounds, **kwargs):
        super().__init__(**kwargs)
        self.bounds = np.array(bounds)

    def func(self, point):
        w = np.abs(point) - self.bounds
        g = max(w[0], max(w[1], w[2]))
        q = np.maximum(w, 0.0)
        l = np.linalg.norm(q)

        if g == 0.0:
            return 0, np.zeros(3)
        elif g > 0.0:
            return l, np.sign(point) * q / l
        else:
            dir = np.zeros(3)
            dir[w == g] = 1.0
            dir = dir / np.linalg.norm(dir)
            return g, np.sign(point) * dir


def union(a: SDF3D, b: SDF3D) -> SDF3D:
    def f(point: NDArray[np.float64]):
        v1 = a(point)
        v2 = b(point)
        if v1[0] < v2[0]:
            return v1
        else:
            return v2

    ret = SDF3D()
    ret.func = f
    return ret


def intersection(a: SDF3D, b: SDF3D) -> SDF3D:
    def f(point: NDArray[np.float64]):
        v1 = a(point)
        v2 = b(point)
        if v1[0] > v2[0]:
            return v1
        else:
            return v2

    ret = SDF3D()
    ret.func = f
    return ret


def subtraction(a: SDF3D, b: SDF3D) -> SDF3D:
    def f(point: NDArray[np.float64]):
        v1 = a(point)
        v2 = b(point)
        if v1[0] > -v2[0]:
            return v1
        else:
            return -v2[0], -v2[1]

    ret = SDF3D()
    ret.func = f
    return ret
