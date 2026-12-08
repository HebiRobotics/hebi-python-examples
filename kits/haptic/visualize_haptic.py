"""Live plots of a HEBI haptic arm: handle pose in 3D, buttons, position and force.

    python -m kits.haptic.visualize_haptic haptic.cfg.yaml

Needs ``hebi_charts`` (HEBI's charting package), which isn't a dependency of
these examples.
"""

from __future__ import annotations

import argparse
import sys
import time
from typing import TYPE_CHECKING

import hebi
import numpy as np
from hebi.experimental import HapticArm

from kits.common.config import find_config

from .haptic_teleop import CONFIG_DIR

try:
    from hebi_charts import hebi_charts
except ImportError:  # optional: checked by require_hebi_charts() before plotting
    hebi_charts = None

if TYPE_CHECKING:
    from .sdf import Sphere


def require_hebi_charts():
    """Exit with an install hint if ``hebi_charts`` is missing. Call it before looking up any hardware."""
    if hebi_charts is None:
        sys.exit("Plotting needs the hebi_charts package (from HEBI Robotics); install it to plot.")


class VisualizeHaptic:
    def __init__(self, haptic: HapticArm):
        self.haptic = haptic

        self.window = hebi_charts.GridWindow(rows=3, cols=2)
        self.scene = self.window.add_scene3d(0, 0, 3, 1)
        self.button_plot = self.window.add_line_chart(0, 1, title="Buttons")
        self.xyz_plot = self.window.add_line_chart(1, 1, title="XYZ")
        self.force_plot = self.window.add_line_chart(2, 1, title="Force")

        colors = (hebi_charts.Color.RED, hebi_charts.Color.GREEN, hebi_charts.Color.BLUE, hebi_charts.Color.BLACK)
        self.button_lines = [self.button_plot.add_line(b, color=c) for b, c in zip(("b1", "b2", "b3", "b4"), colors)]
        self.xyz_lines = [self.xyz_plot.add_line(axis, color=c) for axis, c in zip("xyz", colors)]
        self.force_lines = [self.force_plot.add_line(axis, color=c) for axis, c in zip("xyz", colors)]

        self.handle_frame = self.scene.add_frame(0.1)

    def add_sphere(self, sphere: Sphere):
        points = self.scene.add_points(
            marker_size=2 * sphere.radius, marker_shape=hebi_charts.MarkerShape.SPHERE, color=hebi_charts.Color.RED
        )
        points.add_point(*sphere.translation)

    def start(self):
        self.window.show()

    def update(self, t: float):
        t = float(t)
        wxyz = np.array(self.haptic.orientation, dtype=np.float64)
        self.handle_frame.set_orientation(*wxyz[1:], wxyz[0])  # xyzw
        position = np.array(self.haptic.position, dtype=np.float64)
        self.handle_frame.set_translation(*position)

        # Reads the raw button inputs, so this doesn't consume the press/release events
        # that haptic.get_handle_state() reports to the teleop demo.
        io_b = self.haptic.fbk[0].io.b
        for idx, line in enumerate(self.button_lines, start=1):
            line.add_point(t, io_b.get_int(idx))

        for value, line in zip(position, self.xyz_lines):
            line.add_point(t, float(value))
        for value, line in zip(self.haptic.force, self.force_lines):
            line.add_point(t, float(value))


def main():
    parser = argparse.ArgumentParser(description="Plot a HEBI haptic arm's pose, buttons and force")
    parser.add_argument("haptic_config", metavar="HAPTIC_CONFIG", help="Haptic device config, e.g. haptic.cfg.yaml")
    args = parser.parse_args()

    haptic = HapticArm.from_config(find_config(args.haptic_config, CONFIG_DIR), hebi.Lookup())
    vis = VisualizeHaptic(haptic)

    # Start the haptic inside the try: its thread isn't a daemon, so the program
    # would hang if anything after it failed without the cleanup below.
    try:
        haptic.start()
        vis.start()
        while vis.window.is_showing():
            vis.update(time.time())
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        if haptic.running:
            haptic.stop()


if __name__ == "__main__":
    require_hebi_charts()
    hebi_charts.run_application(main)
