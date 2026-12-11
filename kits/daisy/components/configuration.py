from __future__ import annotations

from typing import TYPE_CHECKING

from kits.common.config import required_user_data

if TYPE_CHECKING:
    from hebi.config import HebiConfig


# ------------------------------------------------------------------------------
# Controller selectors
# ------------------------------------------------------------------------------


def _controller_by_mobile_io_selector(family, name, feedback_frequency):
    import hebi
    from time import sleep
    from kits.common.mobile_io import wait_for_mobile_io
    lookup = hebi.Lookup()
    sleep(2)
    mio = wait_for_mobile_io(lookup, family, name)
    mio._group.feedback_frequency = feedback_frequency
    return mio


# ------------------------------------------------------------------------------
# Configuration and parameters
# ------------------------------------------------------------------------------


class Parameters(object):
    """Used to modify the runtime behavior of a Hexapod."""

    __slots__ = (
        "stance_radius",
        "default_body_height",
        "min_z",
        "max_z",
        "max_r",
        "step_threshold_rotate",
        "step_threshold_shift",
        "joystick_dead_zone",
        "resource_directory",
    )

    def __init__(self, cfg: 'HebiConfig'):
        """The gait parameters in ``cfg``'s user_data. The legs' HRDFs are next to the config file."""
        for name in self.__slots__:
            if name != "resource_directory":
                setattr(self, name, float(required_user_data(cfg, name)))
        self.resource_directory = cfg.config_location


class HexapodConfig(object):
    """Used when starting up a Hexapod."""

    def __init__(self, cfg: 'HebiConfig', imitation=False):
        """Daisy's modules, gains and rates from ``cfg``."""
        self._module_names = list(cfg.names)
        self._family = cfg.families[0]
        self._resources_directory = cfg.config_location
        self._gains_file = cfg.gains['default']
        self._imitation = imitation
        self._find_joystick_strategy = None
        self._robot_feedback_frequency = cfg.feedback_frequency
        self._robot_command_lifetime = int(cfg.command_lifetime * 1000)  # [ms]

    def select_controller_by_mobile_io(self, family, name, feedback_frequency=50):
        """Set the joystick selection strategy to select a mobile IO module
        with the provided family and name."""
        self._find_joystick_strategy = lambda: _controller_by_mobile_io_selector(family, name, feedback_frequency)

    @property
    def module_names(self):
        return self._module_names

    @property
    def family(self):
        return self._family

    @property
    def is_imitation(self):
        return self._imitation

    @property
    def resources_directory(self):
        return self._resources_directory

    @property
    def setup_controller(self):
        return self._find_joystick_strategy

    @property
    def gains_file(self):
        return self._gains_file

    @property
    def robot_feedback_frequency(self):
        return self._robot_feedback_frequency

    @property
    def robot_command_lifetime(self):
        return self._robot_command_lifetime
