"""The unthreaded OmniBase (``update``/``send`` from the main loop), kept for Rosie until it moves to the threaded
``omni_base.OmniBase``."""

import hebi
import numpy as np


class OmniBase:
    WHEEL_RADIUS = 0.0762  # m
    BASE_RADIUS = 0.220  # m (center of omni to origin of base)

    def __init__(self, group):
        self.group = group
        self.base_command = hebi.GroupCommand(group.size)
        self.base_feedback = hebi.GroupFeedback(group.size)
        self.trajectory = None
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

    def update(self, t_now):
        if not self.group.get_next_feedback(reuse_fbk=self.base_feedback):
            return False

        if self.trajectory:
            p, v, _ = self.trajectory.get_state(t_now)
            theta = p[2]

            world_to_local_rot = np.zeros((3, 3))
            world_to_local_rot[0, 0] = np.cos(theta)
            world_to_local_rot[1, 1] = np.cos(theta)
            world_to_local_rot[0, 1] = -np.sin(theta)
            world_to_local_rot[1, 0] = np.sin(theta)
            world_to_local_rot[2, 2] = 1.0

            v_local = world_to_local_rot @ v
            # self.base_command.position = self.start_wheel_pos + p
            self.base_command.velocity = self.vels_base_to_wheel @ v_local
            self.base_command.led.color = self.color
            # print(f"P: {p}")
            # print(f"V: {v}")

    def send(self):
        self.group.send_command(self.base_command)

    def build_smooth_velocity_trajectory(self, dx, dy, dtheta, t_now):
        times = np.array([0, 0.15, 0.9, 1.2])

        cmd_vels = np.zeros(3)
        if self.trajectory is not None:
            _, cmd_vels, _ = self.trajectory.get_state(t_now)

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

        self.trajectory = hebi.trajectory.create_trajectory(times, p, velocities, a)
