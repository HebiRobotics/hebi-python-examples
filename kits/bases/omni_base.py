#!/usr/bin/env python3

import argparse
import os
from time import sleep, time

import hebi
import numpy as np
from hebi.arm import GroupManager
from hebi.util import create_mobile_io


class ChassisVelocity:
    def __init__(self, x: float = 0, y: float = 0, rz: float = 0):
        self.x = x
        self.y = y
        self.rz = rz

    def __repr__(self) -> str:
        return f"ChassisVelocity(x={self.x}, y={self.y}, rz={self.rz})"


def load_gains(group, gains_file):
    gains_command = hebi.GroupCommand(group.size)
    sleep(0.1)

    try:
        gains_command.read_gains(gains_file)
    except Exception as e:
        print(f"Warning - Could not load gains: {e}")
        return

    # Send gains multiple times
    for i in range(3):
        group.send_command(gains_command)
        sleep(0.1)


class OmniBase(GroupManager):
    """A three-wheel omni base, driven by chassis velocity trajectories.

    ``start()`` runs a thread that, each feedback cycle, turns the current
    trajectory into wheel velocities and sends them (see
    ``hebi.arm.GroupManager``). Without a trajectory the wheels are commanded
    to stop, and ``stop()`` stops them once the thread has ended.
    """

    WHEEL_RADIUS = 0.0762  # m
    BASE_RADIUS = 0.220  # m (center of omni to origin of base)

    def __init__(self, group):
        super().__init__(time, group)
        self.chassis_traj = None
        self.color = hebi.Color(0, 0, 0)

        self.vels_base_to_wheel = self._build_jacobian(
            self.BASE_RADIUS, self.WHEEL_RADIUS
        )

    def _build_jacobian(self, base_radius, wheel_radius):
        vels_base_to_wheel = np.zeros((3, 3))
        vels_base_to_wheel[0, 0] = -np.sqrt(3) / 2.0
        vels_base_to_wheel[1, 0] = np.sqrt(3) / 2.0
        vels_base_to_wheel[2, 0] = 0.0

        vels_base_to_wheel[0, 1] = -0.5
        vels_base_to_wheel[1, 1] = -0.5
        vels_base_to_wheel[2, 1] = 1.0

        vels_base_to_wheel[:, 2] = -base_radius
        vels_base_to_wheel /= wheel_radius
        return vels_base_to_wheel

    def _inner_update(self, t):
        if not super()._inner_update(t):
            return False

        command = self.pending_command
        command.effort = np.nan
        if self.chassis_traj is None:
            command.velocity = 0.0
            return True

        p, v, _ = self.chassis_traj.get_state(t)
        theta = p[2]

        world_to_local_rot = np.zeros((3, 3))
        world_to_local_rot[0, 0] = np.cos(theta)
        world_to_local_rot[1, 1] = np.cos(theta)
        world_to_local_rot[0, 1] = -np.sin(theta)
        world_to_local_rot[1, 0] = np.sin(theta)
        world_to_local_rot[2, 2] = 1.0

        v_local = world_to_local_rot @ v
        command.velocity = self.vels_base_to_wheel @ v_local
        command.led.color = self.color
        return True

    def stop(self):
        """Stop the thread, then command the wheels to stop.

        The thread's last command may still have been moving the base.
        """
        log_file = super().stop()
        stop_command = hebi.GroupCommand(self.size)
        stop_command.velocity = 0.0
        self.group.send_command(stop_command)
        return log_file

    def clear_motion(self):
        """Drop the trajectory: the next update commands the wheels to stop."""
        with self.lock:
            self.chassis_traj = None

    def build_smooth_velocity_trajectory(self, dx, dy, dtheta, t_now):
        """Ramp to the chassis velocity ``(dx, dy, dtheta)``, then back to a stop
        1.2 s after ``t_now`` unless a newer trajectory replaces this one."""
        times = np.array([0, 0.15, 0.9, 1.2])

        with self.lock:
            cmd_vels = np.zeros(3)
            if self.chassis_traj is not None:
                _, cmd_vels, _ = self.chassis_traj.get_state(t_now)

            target_vel = np.array([dx, dy, dtheta])

            velocities = np.empty((3, 4))
            velocities[:, 0] = cmd_vels
            velocities[:, 1] = target_vel
            velocities[:, 2] = target_vel
            velocities[:, 3] = 0.0

            self.build_velocity_trajectory(t_now + times, velocities)

    def build_velocity_trajectory(self, times, velocities):

        # start position 0, unconstrained waypoints afterwards
        p = np.full((3, 4), np.nan)
        p[:, 0] = 0

        a = np.zeros((3, 4))

        with self.lock:
            self.chassis_traj = hebi.trajectory.create_trajectory(times, p, velocities, a)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Drive an omni base with a Mobile IO")
    config_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config", "examples")
    parser.add_argument("config", help=f"Base config: a path, or a file name in {config_dir}, e.g. ex_holonomic_omni.cfg.yaml")
    args = parser.parse_args()
    config_path = args.config if os.path.exists(args.config) else os.path.join(config_dir, args.config)
    if not os.path.exists(config_path):
        parser.error(f"No config file '{args.config}' (looked in {config_dir})")
    cfg = hebi.config.load_config(config_path)
    user_data = cfg.user_data or {}

    lookup = hebi.Lookup()
    sleep(2)

    # Base setup
    base_family = cfg.families[0]
    module_names = cfg.names

    # Create group
    group = lookup.get_group_from_names([base_family], module_names)
    if group is None:
        raise RuntimeError(
            f"Could not find OmniBase modules: {module_names} in family '{base_family}'"
        )
    load_gains(group, cfg.gains["omni_wheels"])

    base = OmniBase(group)

    # mobileIO setup
    mio_family = user_data.get("controller_family", cfg.families[0])
    mio_name = user_data.get("controller_name", "mobileIO")
    print("Looking for mobileIO device...")
    while (m := create_mobile_io(lookup, mio_family, mio_name)) is None:
        print(f"Waiting for mobileIO device '{mio_family}/{mio_name}' to come online...")
        sleep(1)
    print("mobileIO device found.")
    m.set_led_color("blue")
    m.update()

    # Print Instructions
    instructions = "B8 - Quit"

    m.clear_text()
    m.add_text(instructions)

    #######################
    ## Main Control Loop ##
    #######################

    # The base's own thread sends the wheel commands
    base.start()
    try:
        while True:
            if not m.update():
                print("Failed to get feedback from MobileIO")
                continue

            # B8 - Quit
            if m.get_button_diff(8) == 1:  # "ToOn"
                # Reset text & color, and quit
                m.clear_text()
                m.set_led_color("transparent")
                break

            dtheta = pow(m.get_axis_state(1), 3) * 2.0
            dx = pow(m.get_axis_state(8), 3)
            dy = pow(m.get_axis_state(7), 3)

            base.build_smooth_velocity_trajectory(dx, dy, dtheta, time())
    finally:
        base.stop()
