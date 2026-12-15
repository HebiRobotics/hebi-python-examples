from __future__ import annotations

import socket
import time
import typing

import hebi
from hebi.arm import GroupManager

if typing.TYPE_CHECKING:
    from hebi._internal.group import Group


class HebiCamera(GroupManager):
    def __init__(self, group: Group):
        super().__init__(time.time, group)

    @staticmethod
    def from_family(family: str, lookup: hebi.Lookup | None = None):
        if lookup is None:
            lookup = hebi.Lookup()
        group = lookup.get_group_from_names(family, ['toolhead', 'cam1'], timeout_ms=2000)
        if group is None:
            raise RuntimeError(f'Could not find HEBI Camera with family {family}')
        return HebiCamera(group)

    def stream_to(self, target: str, bitrate_kbps: int | None = None):
        ip_cmd = hebi.GroupCommand(self.group.size)
        ip_cmd[1].ip_address = socket.gethostbyname(target)
        if bitrate_kbps is not None:
            ip_cmd[1].io.b.set_int(5, bitrate_kbps)
        self.group.send_command(ip_cmd)

    @property
    def light_enable(self):
        return self.pending_command[0].io.e.get_int(1)

    @light_enable.setter
    def light_enable(self, value: bool):
        self.pending_command[0].io.e.set_int(1, 1 if value else 0)

    @property
    def light_pwm(self):
        return self.pending_command[0].io.f.get_float(1)

    @light_pwm.setter
    def light_pwm(self, value: float):
        self.pending_command[0].io.f.set_float(1, value)

    @property
    def zoom_level(self):
        return self.pending_command[1].io.c.get_float(3)

    @zoom_level.setter
    def zoom_level(self, value):
        self.pending_command[1].io.c.set_float(3, value)

    def set_overlay_text(self, txt: str):
        overlay_cmd = hebi.GroupCommand(self.group.size)
        overlay_cmd.append_log = txt
        self.group.send_command(overlay_cmd)

    def clear_overlay_text(self):
        self.set_overlay_text('')
