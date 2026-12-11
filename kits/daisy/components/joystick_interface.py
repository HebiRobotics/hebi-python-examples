import os
import typing

from kits.common.mobile_io import send_layout_until_acked, set_mobile_io_instructions

if typing.TYPE_CHECKING:
    from collections.abc import Callable

    import hebi
    from hebi._internal.mobile_io import MobileIO

    from .hexapod import Hexapod


LAYOUT_FILE = os.path.join(os.path.dirname(__file__), '..', 'layout', 'daisy.json')
STARTUP_LAYOUT_FILE = os.path.join(os.path.dirname(__file__), '..', 'layout', 'daisy_startup.json')

# Mobile IO channels, matching the layout files
STANCE_BUTTON = 1  # toggle: stance mode / step mode
STAND_UP_BUTTON = 2  # startup layout only: starts the stand-up sequence
QUIT_BUTTON = 8
ROTATE_AXIS = 1  # left joystick, horizontal
HEIGHT_AXIS = 4  # slider
TRANSLATE_Y_AXIS = 7  # right joystick, horizontal
TRANSLATE_X_AXIS = 8  # right joystick, vertical


# ------------------------------------------------------------------------------
# Startup
# ------------------------------------------------------------------------------


def wait_for_stand_up(mio: 'MobileIO', keep_waiting: 'Callable[[], bool]') -> bool:
    """Show the startup layout and wait for the operator to press Stand Up.

    Returns ``True`` on Stand Up; ``False`` on Quit, or once ``keep_waiting()``
    is false (e.g. Ctrl+C). Daisy isn't commanded meanwhile. A press only
    counts once the button has been seen released on the startup layout, so a
    button held from before can't start Daisy. Without Mobile IO feedback it
    keeps waiting.
    """
    send_layout_until_acked(mio, STARTUP_LAYOUT_FILE)
    set_mobile_io_instructions(mio, "Press Stand Up to start Daisy")
    released = False
    while keep_waiting():
        if not mio.update(timeout_ms=100):
            continue
        if mio.get_button_state(QUIT_BUTTON):
            return False
        pressed = bool(mio.get_button_state(STAND_UP_BUTTON))
        if pressed and released:
            return True
        released = released or not pressed
    return False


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
