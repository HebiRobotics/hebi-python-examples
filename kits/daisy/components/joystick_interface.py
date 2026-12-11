import os
import typing

from kits.common.mobile_io import send_layout_until_acked

if typing.TYPE_CHECKING:
    import hebi

    from .hexapod import Hexapod


LAYOUT_FILE = os.path.join(os.path.dirname(__file__), '..', 'layout', 'daisy.json')

# Mobile IO channels, matching the layout file
STANCE_BUTTON = 1  # toggle: stance mode / step mode
QUIT_BUTTON = 8
ROTATE_AXIS = 1  # left joystick, horizontal
HEIGHT_AXIS = 4  # slider
TRANSLATE_Y_AXIS = 7  # right joystick, horizontal
TRANSLATE_X_AXIS = 8  # right joystick, vertical


# ------------------------------------------------------------------------------
# Register event handlers
# ------------------------------------------------------------------------------


def deadzone_clip_scaled(hexapod, out_scale, dz_scale=1.0):
    def calculate(val):
        if abs(val) <= hexapod.joystick_dead_zone * dz_scale:
            return 0.0
        else:
            return val * out_scale
    return calculate


def register_hexapod_event_handlers(hexapod: 'Hexapod'):
    mio = hexapod.mobile_io

    send_layout_until_acked(mio, LAYOUT_FILE)
    hexapod.add_on_stop_callback(lambda: mio.resetUI())

    translation_vel_calc = deadzone_clip_scaled(hexapod, 0.175)
    rotation_vel_calc = deadzone_clip_scaled(hexapod, 0.4)
    last_stance_value = 0

    def feedback_handler(fbk: 'hebi.GroupFeedback'):
        nonlocal last_stance_value
        io = fbk[0].io
        stance_value = io.b.get_int(STANCE_BUTTON)
        if io.b.get_int(QUIT_BUTTON) == 1:
            hexapod.request_stop()
        elif stance_value != last_stance_value:
            hexapod.toggle_mode()
            last_stance_value = stance_value
        else:
            hexapod.set_translation_velocity_x(translation_vel_calc(io.a.get_float(TRANSLATE_X_AXIS)))
            # Y is flipped because the joystick XY frame is left handed
            # if Z is up (which is what's intuitive)
            hexapod.set_translation_velocity_y(-translation_vel_calc(io.a.get_float(TRANSLATE_Y_AXIS)))
            hexapod.set_translation_velocity_z(translation_vel_calc(io.a.get_float(HEIGHT_AXIS)))
            hexapod.set_rotation_velocity_z(rotation_vel_calc(io.a.get_float(ROTATE_AXIS)))

    mio._group.add_feedback_handler(feedback_handler)
