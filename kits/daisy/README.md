# Daisy Python Demo

## Requirements

### Controller

The demo requires a Mobile IO device acessible from the computer running the demo.

### Software Requirements 
* [HEBI Python API](https://pypi.org/project/hebi-py/)

## Assembling / Setting Up Daisy

If you are assembling Daisy, you can follow the assembly instructions found at:
http://docs.hebi.us/resources/kits/assyInstructions/X-Series_Hexapod.pdf

Gains, control parameters, and kinematic information come from the files below. If you want to view or change these parameters, edit them there.
- Daisy's family, module names, feedback rate and gait parameters are in [daisy.cfg.yaml](resources/daisy.cfg.yaml).
- Actuator gains can be found in [gains18.xml](resources/gains18.xml).
- The HRDF files that define the kinematics of the robot can be found in the [resources/](resources/) folder.

## Running

From the root of this repository, run the demo as a module, with Daisy's config:
```sh
python3 -m kits.daisy.daisy daisy.cfg.yaml
```

The config is a path, or a file name in [resources](resources). [daisy.cfg.yaml](resources/daisy.cfg.yaml) gives Daisy's family, module names, gains and gait parameters.

**Only Python 3 is supported.** Python 2 has been discontinued. Please upgrade to run this demo!

**Note:** By default, the demo will look for a Mobile IO device in Daisy's family (`Daisy`) named `mobileIO`. You can change the family and name with `--mobile-io-family` and `--mobile-io-name`.

## Coordinate frame convention

![Coordinate Convention](resources/images/daisy_coordinates_small.png)

* `X` = forward (from driver's perspective)
* `Y` = left (from driver's perspective)
* `Theta` = counter-clockwise rotation

## Controls

On startup the Mobile IO shows [layout/daisy_startup.json](layout/daisy_startup.json), and Daisy doesn't move until you press **Stand Up**; **Quit** there ends the demo without moving. Daisy then stands up, and the Mobile IO switches to the driving layout in [layout/daisy.json](layout/daisy.json). To change the controls, edit those files and the channel numbers at the top of [components/joystick_interface.py](components/joystick_interface.py).

### Mobile IO

| Input      | Command   | Note  |
| ----------------- | ----------------- | ----------- |
| Right Joystick (`A8` and `A7`)  | Base X-Y Velocity (forward/back, left/right) |  |
| Left Joystick (`A1`) | Base Theta Velocity (turning) |  |
| Slider (`A4`) | Chassis Z Velocity (body height up and down) |  | 
| Button (`B1`) | Toggle Stance Mode / Step Mode | When in stance mode the robot chassis will shift around due to the joystick velocity commands, but the feet will not move. The button is highlighted when in stance mode. |
| Button (`B8`) | Exit the demo. | The border of the the HEBI Mobile I/O app will no longer be highlighted green after exiting. |

![Controller Image](resources/images/controller.png)

Note that even though the image above notes 'Pitch', this demo does not currently control pitch.
