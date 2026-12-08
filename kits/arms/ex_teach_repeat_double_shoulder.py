#!/usr/bin/env python3

import hebi
from time import time, sleep
from hebi_util import load_config_from_args, wait_for_mobile_io

# A double shoulder arm config, whose DoubledJointMirror plugin drives the second shoulder actuator
example_config = load_config_from_args("Teach a double shoulder arm waypoints by hand, then play them back", "A-2099-07.cfg.yaml")

# Set up to find actuators on the network
lookup = hebi.Lookup()
sleep(2)

# Create Arm object, with its gains and plugins
arm = hebi.arm.create_from_config(example_config, lookup)

# Create mobileIO object, in the arm's family
m = wait_for_mobile_io(lookup, example_config.families[0])
m.set_led_color("blue")  # as we start in grav comp
m.clear_text()  # Clear any garbage on screen
m.update()


# Demo Variables
abort_flag = False
run_mode = "training"
goal = hebi.arm.Goal(arm.size)

# Print Instructions
instructions = """B1 - Add waypoint (stop)
B2 - Add waypoint (flow)
A3 - Up/down for longer/shorter time to waypoint
B3 - Toggle training/playback
B4 - Clear waypoints
B8 - Quit
"""
print(instructions)
m.clear_text()
m.add_text(instructions)

#######################
## Main Control Loop ##
#######################

last_mio_recv = time()

while not abort_flag:
    arm.update()  # update the arm
    arm.send()

    t = time()
    if m.update(0.0):
        last_mio_recv = t
    else:
        if t - last_mio_recv > 1.0:
            print("Failed to get feedback from MobileIO")
        continue

    slider3 = m.get_axis_state(3)

    # B8 - Quit
    if m.get_button_diff(8) == 1:  # "ToOn"
        m.set_led_color("transparent")
        m.clear_text()
        abort_flag = True
        break

    if run_mode == "training":
        # B1 - add waypoint (stop)
        if m.get_button_diff(1) == 1:  # "ToOn"
            print("Stop waypoint added")
            goal.add_waypoint(t=slider3 + 3.0, position=arm.last_feedback.position, velocity=[0] * arm.size)

        # B2 - add waypoint (flow)
        if m.get_button_diff(2) == 1:  # "ToOn"
            print("Flow waypoint added")
            goal.add_waypoint(t=slider3 + 3.0, position=arm.last_feedback.position)

        # B3 - toggle training/playback
        if m.get_button_diff(3) == 1:  # "ToOn"
            # Check for more than 2 waypoints
            if goal.waypoint_count > 1:
                print("Switching to playback mode")
                run_mode = "playback"
                m.set_led_color("green")
                arm.set_goal(goal)
            else:
                print("At least two waypoints are needed")

        # B4 - clear waypoints
        if m.get_button_diff(4) == 1:  # "ToOn"
            print("Waypoints cleared")
            goal.clear()

    elif run_mode == "playback":
        # B3 toggle training/playback
        if m.get_button_diff(3) == 1:  # "ToOn"
            print("Switching to training mode")
            arm.cancel_goal()
            run_mode = "training"
            m.set_led_color("blue")

        # replay through the path again once the goal has been reached
        if arm.at_goal:
            arm.set_goal(goal)
