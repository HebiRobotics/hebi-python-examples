"""Feel a virtual sphere with a HEBI haptic arm (no robot arm needed).

    python -m kits.haptic.haptic_obstacle_demo haptic.cfg.yaml [--radius 0.25] [--center 0.3 0 0] [--stiffness 400] [--plot]

Move the handle into the sphere and it pushes back out, harder the deeper you
go. ``--plot`` also shows the handle's pose, buttons and force (needs
``hebi_charts``, see ``visualize_haptic.py``). Ctrl+C to quit.
"""

from __future__ import annotations

import argparse
import time

import hebi
from hebi.experimental import ForceFeedbackFrame, HapticArm

from kits.common.config import find_config

from .force_feedback import obstacle_force, stop_haptic
from .haptic_teleop import CONFIG_DIR
from .sdf import Sphere

LOOP_PERIOD = 0.005  # s


def main():
    parser = argparse.ArgumentParser(description="Feel a virtual sphere with a HEBI haptic arm")
    parser.add_argument("haptic_config", metavar="HAPTIC_CONFIG", help="Haptic device config, e.g. haptic.cfg.yaml")
    parser.add_argument("--radius", type=float, default=0.25, help="Sphere radius (m)")
    parser.add_argument("--center", type=float, nargs=3, default=[0.3, 0.0, 0.0], help="Sphere center in the haptic's base frame (m)")
    parser.add_argument("--stiffness", type=float, default=400.0, help="N/m")
    parser.add_argument("--plot", action="store_true", help="Show live plots (needs hebi_charts)")
    args = parser.parse_args()
    if args.plot:
        from .visualize_haptic import VisualizeHaptic, hebi_charts, require_hebi_charts

        require_hebi_charts()  # before the (slow) device lookup

    sphere = Sphere(args.radius, translation=args.center, stiffness=args.stiffness)
    haptic = HapticArm.from_config(find_config(args.haptic_config, CONFIG_DIR), hebi.Lookup())

    def run():
        vis = None
        if args.plot:  # the windows are created inside hebi_charts.run_application
            vis = VisualizeHaptic(haptic)
            vis.add_sphere(sphere)
            vis.start()
        try:
            haptic.start()
            while vis is None or vis.window.is_showing():
                haptic.set_force_feedback(obstacle_force(sphere, haptic.position), ForceFeedbackFrame.BASE)
                if vis is not None:
                    vis.update(time.time())
                time.sleep(LOOP_PERIOD)
        except KeyboardInterrupt:
            pass
        finally:
            stop_haptic(haptic)

    if args.plot:
        hebi_charts.run_application(run)
    else:
        run()


if __name__ == "__main__":
    main()
