# Igor Balancing Robot Python Demo

## Requirements

### Controller

The demo can be run using a Mobile IO device acessible from the computer running the demo. This can be either:

* HEBI's Mobile IO app on an Android or iOS device
* A joystick or keyboard connected through [HEBI Input](http://docs.hebi.us/tools.html#hebi-input)

### Software Requirements 
* [HEBI Python API](https://pypi.org/project/hebi-py/)

## Running

Simply run the `igor2_demo.py` file located at `kits/igor2`. You can run this in a terminal by executing
```sh
python3 igor2_demo.py
```

**Note:** By default, the demo will look for a Mobile IO device in Igor's family (`T-gor`) named `mobileIO`. To use another, set `mobile_io_family` and `mobile_io_name` in the `resources/config.yml` file, or creating your own config file and changing the file referenced in `igor2_demo.py`.

## Controls

The demo sends the MobileIO layouts in [layout/idle.json](layout/idle.json) and [layout/run.json](layout/run.json). To change the controls, edit those files and the channel numbers at the top of [components/joystick_interface.py](components/joystick_interface.py).

The exact layout of the application may appear slightly different on your device than what is shown, but the behavior should match:
![mobile io igor](resources/mobile_io_igor.jpg)
