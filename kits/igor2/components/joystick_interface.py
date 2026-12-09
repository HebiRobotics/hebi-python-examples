import os
import typing

import numpy as np

if typing.TYPE_CHECKING:
  from .igor import Igor
  from hebi._internal.mobile_io import MobileIO
  from hebi import GroupFeedback


_LAYOUT_DIR = os.path.join(os.path.dirname(__file__), '..', 'layout')
IDLE_LAYOUT_FILE = os.path.join(_LAYOUT_DIR, 'idle.json')
RUN_LAYOUT_FILE = os.path.join(_LAYOUT_DIR, 'run.json')

# Mobile IO channels, matching the layout files
QUIT_BUTTON = 1  # idle layout
START_BUTTON = 3  # idle layout: leave idle and start balancing
BALANCE_TOGGLE_BUTTON = 2  # toggle: on turns the balance controller off
SOFT_SHUTDOWN_BUTTON = 4
RAISE_ARM_BUTTON = 6
LOWER_ARM_BUTTON = 8
ARM_Y_AXIS = 1  # arms joystick, horizontal
ARM_X_AXIS = 2  # arms joystick, vertical
STANCE_HEIGHT_AXIS = 3  # slider
I_TERM_AXIS = 5  # slider
WRIST_AXIS = 6  # slider
CHASSIS_YAW_AXIS = 7  # body joystick, horizontal
CHASSIS_VEL_AXIS = 8  # body joystick, vertical

# ------------------------------------------------------------------------------
# Binding event handler parameters
# ------------------------------------------------------------------------------


def deadzone_clip(igor: 'Igor'):
  def calculate(val):
    if abs(val) <= igor._joy_dead_zone:
      return 0.0
    else:
      return val
  return calculate


def deadzone_clip_scaled(igor: 'Igor', dz_scale, out_scale):
  def calculate(val):
    if abs(val) <= igor._joy_dead_zone * dz_scale:
      return 0.0
    else:
      return val * out_scale
  return calculate


# ------------------------------------------------------------------------------
# Register event handlers
# ------------------------------------------------------------------------------


class IgorControlState(object):

  __slots__ = ('_balance_controller_enabled', '_soft_shutdown_enabled')
  def __init__(self):
    self._balance_controller_enabled = True
    self._soft_shutdown_enabled = False

  @property
  def soft_shutdown_enabled(self):
    return self._soft_shutdown_enabled
  
  @soft_shutdown_enabled.setter
  def soft_shutdown_enabled(self, value):
    self._soft_shutdown_enabled = value


def _add_event_handlers(igor: 'Igor', controller: 'MobileIO'):

  arm_vel_calc = deadzone_clip_scaled(igor, 1.0, 0.5)
  chassis_vel_calc = deadzone_clip_scaled(igor, 1.0, 0.4)
  chassis_yaw_calc = deadzone_clip_scaled(igor, 1.0, 25.0 * igor.wheel_radius / igor.wheel_base)
  igor_state = IgorControlState()


  def fbk_handler(fbk: 'GroupFeedback'):
    io = fbk[0].io
    if io.b.get_int(QUIT_BUTTON) == 1 and igor.started:
      igor.request_stop()

    igor.set_balance_controller_state(not bool(io.b.get_int(BALANCE_TOGGLE_BUTTON)))

    vel = arm_vel_calc(io.a.get_float(ARM_X_AXIS))
    igor.left_arm.set_x_velocity(vel)
    igor.right_arm.set_x_velocity(vel)
    vel = arm_vel_calc(io.a.get_float(ARM_Y_AXIS))
    igor.left_arm.set_y_velocity(-vel)
    igor.right_arm.set_y_velocity(-vel)

    raise_button_value = io.b.get_int(RAISE_ARM_BUTTON)
    lower_button_value = io.b.get_int(LOWER_ARM_BUTTON)
    if raise_button_value == 1 and lower_button_value == 1:
      pass
    elif lower_button_value:
      igor.left_arm.set_z_velocity(-0.2)
      igor.right_arm.set_z_velocity(-0.2)
    elif raise_button_value:
      igor.left_arm.set_z_velocity(0.2)
      igor.right_arm.set_z_velocity(0.2)
    else:
      igor.left_arm.set_z_velocity(0.0)
      igor.right_arm.set_z_velocity(0.0)

    igor.chassis.set_directional_velocity(chassis_vel_calc(io.a.get_float(CHASSIS_VEL_AXIS)))
    igor.chassis.set_yaw_velocity(chassis_yaw_calc(io.a.get_float(CHASSIS_YAW_AXIS)))
    i_term = io.a.get_float(I_TERM_AXIS)
    # Without the slider on the screen (NaN), -1: no I term
    igor.chassis.set_i_term_adjustment(-1 if np.isnan(i_term) else i_term)

    if io.b.get_int(SOFT_SHUTDOWN_BUTTON) == 1:
      igor_state.soft_shutdown_enabled = True
      # The Leg class has a software position limit which will set actual velocity to 0 if getting near the safety limits
      igor.left_leg.set_knee_velocity(1.0)
      igor.right_leg.set_knee_velocity(1.0)
    else:
      igor_state.soft_shutdown_enabled = False

    igor.allow_transition_to_idle(igor_state.soft_shutdown_enabled)

    # Only do this if soft shutdown is currently being requested
    if not igor_state.soft_shutdown_enabled:
      val = deadzone_clip_scaled(igor, 5.0, -1.0)(io.a.get_float(STANCE_HEIGHT_AXIS))
      igor.left_leg.set_knee_velocity(val)
      igor.right_leg.set_knee_velocity(val)

    vel = deadzone_clip(igor)(io.a.get_float(WRIST_AXIS))
    igor.left_arm.set_wrist_velocity(vel)
    igor.right_arm.set_wrist_velocity(vel)

  controller._group.add_feedback_handler(fbk_handler)


def register_igor_event_handlers(igor: 'Igor'):
  """
  Registers all Igor joystick event handlers
  """
  _add_event_handlers(igor, igor._mobile_io)
