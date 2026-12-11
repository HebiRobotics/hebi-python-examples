import os, yaml

# ------------------------------------------------------------------------------
# Configuration
# ------------------------------------------------------------------------------

class Igor2Config(object):
    """
    Used when starting up Igor II.
    """
    def __init__(self, filename):
        resource_path = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'resources'))
        with open(filename) as config_file:
            config = yaml.safe_load(config_file)
            self.module_names = config['names']
            self.family = config['families']
            self.gains_xml = os.path.join(resource_path, config['gains'])
            self.command_lifetime = config['command_lifetime']
            self.feedback_frequency = config['feedback_frequency']
            
            # The Mobile IO is looked for in Igor's family, named mobileIO, unless the config says otherwise
            self._mobile_io_name = config.get('mobile_io_name', 'mobileIO')
            self._mobile_io_family = config.get('mobile_io_family', self.family)
            self._mobile_io_frequency = config['mobile_io_frequency']

            self.lean_p = config['lean_p']
            self.lean_i = config['lean_i']
            self.lean_d = config['lean_d']
            self.max_wheel_velocity = config['max_wheel_velocity']
            self.velocity_p = config['velocity_p']
            self.velocity_i = config['velocity_i']
            self.velocity_d = config['velocity_d']

            self.enable_logging = config['enable_logging']

    # Return a mobile IO object (blocking until it is found)
    def get_controller(self):
        import hebi
        from kits.common.mobile_io import wait_for_mobile_io
        mio = wait_for_mobile_io(hebi.Lookup(), self._mobile_io_family, self._mobile_io_name)
        mio._group.feedback_frequency = self._mobile_io_frequency
        return mio