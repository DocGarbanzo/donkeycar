# Building a car from a car yaml file

A car is described by a yaml file, `car.yaml` in the car folder. It lists the
parts of the vehicle loop in the order they run. The car runs from its folder
with:

```zsh
cd ~/mycar
donkey drive --template car.yaml [car options]
```

`donkey drive --template car.yaml --help` lists the car options, which the
yaml file declares in its `options` block. `donkey drive --template car.yaml
--analyze [file.pdf]` does not drive: it prints the car loop analysis and
writes the loop graph to a PDF (default `car_loop.pdf`).

## Car templates and their commands

`donkey createcar --template <name>` copies `donkeycar/templates/<name>.yaml`
to `car.yaml` in the car folder. A car template with more commands than
driving, like a calibration, ships them as `<name>_<command>.yaml`; these are
copied to `<command>.yaml`, so the car runs
`donkey drive --template calibrate.yaml`. Because of this rule, no template
may be named like another template followed by `_`. `donkey update
--template <name>` copies all of these files again and replaces the car's
copies.

## Configuration

The settings of all shipped car templates have their defaults in one file,
the central config `donkeycar/templates/config.py`. A car folder has no
`config.py`. Its `myconfig.py` holds the settings of that car that differ
from the central config. `donkey createcar` writes `myconfig.py` with the
central config appended as comments, so all settings are at hand.

A car made before the central config still has a `config.py`. Run
`donkey update` in its folder once: it appends the settings of `config.py`
that differ from the central config to `myconfig.py`, keeps both old files as
`*.bak` and removes `config.py`. `donkey drive` refuses to start while a
`config.py` is there.

Some settings were renamed because templates used one name for different
things:

| Old name in cv_control | New name |
|---|---|
| `PID_P`, `PID_I`, `PID_D` | `CV_PID_P`, `CV_PID_I`, `CV_PID_D` |
| `PID_P_DELTA`, `PID_D_DELTA` | `CV_PID_P_DELTA`, `CV_PID_D_DELTA` |
| `THROTTLE_STEP` | `CV_THROTTLE_STEP` |

| Old name in donkey3 and donkey5 | New name |
|---|---|
| `PID_P`, `PID_I`, `PID_D` | `SPEED_PID_P`, `SPEED_PID_I`, `SPEED_PID_D` |

`PID_P`, `PID_I` and `PID_D` keep their meaning of the path_follow car.
`donkey update` moves these settings under their new names: from a
`config.py` with `SCAN_Y` and `TARGET_PIXEL` (cv_control) or with
`ODOMETER_GPIO` or `LAP_TIMER_GPIO` (donkey3, donkey5). Where the car's
`myconfig.py` sets an old name and not the new one, it appends
`NEW_NAME = OLD_NAME`. A car whose `config.py` was moved before these
renames gets the same lines from `donkey update`, which reads the kind of
car from `config.py.bak`.

## The car yaml file

```yaml
description: what this car does
options:                  # command line options of `donkey drive`
  model: null             # --model VALUE
  js: false               # --js, a flag
values:                   # derived once, in order; expressions see val.NAME
  model_type: = opt.type or cfg.DEFAULT_MODEL_TYPE
memory:                   # values in memory before the first loop
  user/mode: user
loop:                     # arguments of Vehicle.start()
  rate_hz: = cfg.DRIVE_LOOP_HZ
  max_loop_count: = cfg.MAX_LOOPS
resources:                # shared objects that are not parts
  - name: pid
    type: transform.PIDController
    arguments: {p: = cfg.PID_P}
parts:                    # the loop, in the order it runs
  - include: common/web_controller.yaml
    enable: not opt.js
  - type: camera.PiCamera
    name: camera
    enable: cfg.CAMERA_TYPE == 'PICAM'
    arguments: {image_w: = cfg.IMAGE_W, image_h: = cfg.IMAGE_H}
    outputs: [cam/image_array]
    threaded: true
  - resource: pid         # a resource that is also a part of the loop
    inputs: [cte]
    outputs: [pilot/angle]
```

- **type** names what to make: a creator registered in
  `donkeycar/assembly/creators.py`, or the dotted path of a class or
  function. A dotted path is first looked up in `donkeycar.parts`, so
  `camera.PiCamera` is `donkeycar.parts.camera.PiCamera`.
- **arguments** are the keyword arguments of the class or creator.
- A string that starts with `=` is a Python expression. `enable` is always an
  expression. Expressions see `cfg` (the configuration), `opt` (the options
  of this run), `val` (the `values` block: values derived once from `cfg`
  and `opt`, so each is written in one place), `memory` (the vehicle
  memory), `res` (the resources) and `fn` (the plan functions). `enable`,
  `inputs`, `outputs`, `threaded` and `run_condition` cannot use `res`,
  because they are known before anything is made.
- Plan functions are registered with `@plan_function` in
  `donkeycar/assembly/creators.py`, for decisions the plan takes before any
  part is made. `fn.pilot_type(cfg, model_path, model_type)` is the model
  type from the pilot database (or the given one); it also takes the
  settings the model was trained with, like `TRANSFORMATIONS`, from the
  database into cfg, as the old templates did before they made their
  pilot. A car computes it once in its `values` block, so every later
  expression reads `val.model_type` and the trained settings from `cfg`.
  `fn.pilot_uses_lap_pct(cfg, model_type)` tells if a pilot of that type
  reads lap percentages.
- A dictionary with a `type` key inside the arguments is made as an object
  and passed in, for example a pin inside an actuator:
  `pwm_pin: {type: pins.pwm_pin_by_id, arguments: {pin_id: = cfg.PIN}}`.
- A list item `{enable: <expression>, items: [...]}` adds its items only if
  the expression is true:
  `inputs: [cam/image_array, {enable: cfg.HAVE_ODOM, items: [enc/speed]}]`.
  The items may also be an expression that gives a list, like the keys of a
  comma separated setting:
  `inputs: [{enable: true, items: "= cfg.KEYS.split(',')"}, cam/image_array]`.
  Use a yaml anchor to give the same list to a part's arguments and inputs,
  like the keys a tub writer records. Because of this, a dictionary in a
  list must not have a key `enable` or `items` for any other purpose.
- **include** inserts the resources and parts of another yaml file. It is
  looked up next to the including file, then in `donkeycar/templates`.
- An unknown key in any entry is an error, which catches typos.

## Shipped car yaml files and includes

`donkeycar/templates/complete.yaml` is the drive command of the complete
template. Its options: `--model PATH` drives with a pilot, `--type TYPE` sets
the model type (default `localizer` with `TRAIN_LOCALIZER`, `behavior` with
`TRAIN_BEHAVIORS`, else `DEFAULT_MODEL_TYPE`), `--js` uses the physical
controller, `--camera single|stereo`, and `--meta 'key:value,key:value'`
adds comma separated tub metadata to `METADATA`.

Groups of parts that several car yaml files use are in
`donkeycar/templates/common`. Each file's `description` says what it adds,
which resources it declares or expects and which car options it reads:

| Include | What it adds |
|---|---|
| `simulator.yaml` | the donkey gym simulator, with `DONKEY_GYM` or the car value `simulator`, and the resource `hide_cuda` with `DONKEY_GYM`; made by the creator `donkey_gym`, which starts a simulator only if none answers at `SIM_HOST` |
| `odometry.yaml` | encoders and pose estimation, with `HAVE_ODOM` |
| `camera.yaml` | the camera of `CAMERA_TYPE`; option `camera` `single` or `stereo` (`single_camera.yaml`, `stereo_camera.yaml`) |
| `imu.yaml` | the IMU, with `HAVE_IMU` |
| `user_controller.yaml` | web controller, web buttons, behavior mapper and, with option `js` or `USE_JOYSTICK_AS_DEFAULT`, the physical controller; the car value `web_image` (default `ui/image_array`) names the image the web page shows |
| `input_device.yaml` | only the resource `input_controller`, the physical controller of `CONTROLLER_TYPE`, or of the car value `controller_type` |
| `behavior_mapper.yaml` | only the resource `mapper`, the behavior mapper of the behavior map |
| `controller_events.yaml` | the physical controller of `input_device.yaml` publishing its events, without a behavior mapper |
| `physical_controller.yaml` | the physical controller without the web controller, writing `user/angle`, `user/throttle` and `user/mode` (basic, simulator) |
| `driving_behaviors.yaml` | the parts the controller's behaviors drive, including `stop_vehicle.yaml` |
| `drivetrain.yaml` | the drivetrain of `DRIVE_TRAIN_TYPE` (`drivetrain_types.yaml`) |
| `pwm_servo_esc.yaml`, `pca9685_servo_esc.yaml` | a steering servo and an ESC on PWM pins (`PWM_STEERING_THROTTLE`, and the servo of `SERVO_HBRIDGE_*`) or on a PCA9685 board (`I2C_SERVO`), as the resources `steering` and `throttle`, so the calibration can set their pulses; they read the keys of the car values `steering_key` and `throttle_key` (default `steering`, `throttle`) and run threaded unless the car value `servo_esc_threaded` is false |
| `donkeycar_logger.yaml` | the resource `donkeycar_logger`, set to DEBUG with the car option `verbose`, else left at its level |
| `status_led.yaml` | the status LED, with `HAVE_RGB_LED`; expects the value `model_type` |
| `pilot.yaml` | with option `model`, the resource `pilot` and the parts that reload it when its file changes; expects the value `model_type` |
| `publish_camera.yaml` | the camera image as JPEG over TCP, with `PUB_CAMERA_IMAGES` |
| `record_behaviors.yaml` | erasing records; expects the resource `tub_writer` |
| `auto_record.yaml` | recording that follows the throttle, with `AUTO_RECORD_ON_THROTTLE` |
| `oled.yaml` | the SSD1306 OLED display, with `USE_SSD1306_128_32` |
| `pid_tuning.yaml` | the behaviors that step the P and D gains of a PID controller; expects the resource `pid` and the values `pid_p_delta` and `pid_d_delta` |

An include reads a car option that a car file may not declare with
`getattr(opt, 'name', default)`, so the car file declares only the options
it wants on its command line.  In the same way an include reads a value
that only some car files set in their `values` block with
`getattr(val, 'name', default)`: `basic.yaml` sets `controller_type` to
`pigpio_rc` with `USE_RC`, so `input_device.yaml` gives the RC receiver,
and `simulator.yaml` sets `simulator` to true, so `simulator.yaml` of
`common` drives without `DONKEY_GYM`. A setting an include needs from the
including car that is not a command line option, like the steps of
`pid_tuning.yaml`, is a value of the car's `values` block, read as
`val.name`.

### More car yaml templates

| File | What the car does |
|---|---|
| `square.yaml` | No hardware: the web controller moves a square in a fake camera image, a pilot of `DEFAULT_MODEL_TYPE` (`--model`) can learn to follow it, records go to a new tub folder per run; train with `donkey train`. The square follows the user steering and throttle only, so a pilot cannot move it, as in the old template. |
| `calibrate.yaml` | The web page `/calibrate` sets the pulses of a `PWM_STEERING_THROTTLE`, `I2C_SERVO` or `MM1` drive train while the car runs. |
| `just_drive.yaml` | Drives a PCA9685 servo and ESC with the constant `JUST_DRIVE_STEERING` and `JUST_DRIVE_THROTTLE`. |
| `basic.yaml` | Camera, web page and an RC receiver (`USE_RC`) or a physical controller (`USE_JOYSTICK_AS_DEFAULT`), a pilot (`--model`, `--type`), the drivetrain of `DRIVE_TRAIN_TYPE` (`basic.py` always drove a PCA9685) and a tub. With `USE_RC` the receiver's third channel erases the last `DRIVE_LOOP_HZ` records. |
| `basic_calibrate.yaml` | Prints the three channels of the RC receiver, to centre the transmitter's trims. |
| `simulator.yaml` | Drives in the donkey gym simulator from the web page, or with `--js` or `USE_JOYSTICK_AS_DEFAULT` from a physical controller alone; a pilot (`--model`, `--type`) reloaded when its file changes; `--meta` adds tub metadata. Train with `donkey train`. |
| `path_follow.yaml` | Records a path while the user drives and follows it with a PID pilot on the cross track error, or with `PATH_USE_LOOKAHEAD` a pure pursuit pilot. The pose comes from odometry, an Intel T265, GPS or the Mighty camera (`HAVE_MIGHTY`). The behaviors `save_path`, `load_path`, `erase_path` and `reset_origin` manage the path; a saved `PATH_FILENAME` is loaded at start. Options `--js`, `--camera`. |
| `cv_control.yaml` | Drives on a computer vision controller, by default `LineFollower` (`CV_CONTROLLER_MODULE`, `CV_CONTROLLER_CLASS`), with the `CV_PID_*` and `CV_THROTTLE_STEP` settings; refuses a monochrome camera for `LineFollower` before any hardware is made. Records the camera image, steering and throttle. Options `--js`, `--camera`. |

### Cars with several commands

A template whose old `manage.py` had several commands has one yaml file per
command: `<name>.yaml` drives, `<name>_<command>.yaml` runs the command. In
the car folder these are `car.yaml` and `<command>.yaml`, so a donkey5 car
calibrates with `donkey drive --template calibrate.yaml`.

- donkey5: `donkey5.yaml`, `donkey5_calibrate.yaml`, `donkey5_stream.yaml`,
  `donkey5_led.yaml`, `donkey5_pwm.yaml`, `donkey5_pulsein.yaml`
- donkey3: `donkey3.yaml`, `donkey3_calibrate.yaml`, `donkey3_stream.yaml`,
  `donkey3_led.yaml`, `donkey3_gym.yaml`, `donkey3_bench.yaml`

The donkey3 and donkey5 cars share these includes of `common`:
`donkey_pilot.yaml` (the pilot, its inputs and its reloading), which
includes `donkey_pilot_model.yaml` (the resource `pilot` of the car value
`model_type`) and `donkey_image_transformations.yaml` (the trained
transformations, in place); `donkey_speed_pid.yaml` (driving by speed),
`donkey_control_switch.yaml` (user or pilot throttle),
`donkey_pilot_wipe.yaml` (wiping when the user takes over from a
recording pilot; reads the car value `loop_hz`), `picamera.yaml`,
`lap_timer.yaml`, `donkey3_odometer.yaml`, `donkey3_rc_receiver.yaml`,
`donkey5_rc_receiver.yaml` and `donkeycar_logger.yaml`. Their option
`--verbose` sets the donkeycar logger to DEBUG.

The template `arduino_drive` was removed: the Arduino classes it drove are
no longer in `actuator.py`. The Python car templates (`<name>.py` with
`cfg_<name>.py`, run as `manage.py`) were removed as well; every car is a
car yaml file.

## Parts talk through memory only

Parts exchange data only through vehicle memory: what a part reads is in its
`inputs` and `run_condition`, what it writes is in its `outputs`. An object
that several parts must share is declared once as a resource, for example a
PID controller whose gains one part trims while another uses them, or a
pilot that one part runs and another reloads when its model file changes.
Parts receive resources as arguments; the loop report and the PDF list
which parts use each resource, so every link that does not go through
memory is visible. Resources are made before any part, in the order they
are declared, except that a resource comes after the resources its
arguments name, so a car file can pass a resource of a file it includes. A
resource may also be a function called only for its effect, such as
`donkeycar.utils.hide_cuda_devices` before a pilot is made.

A few parts write into memory directly rather than through outputs, like the
input controller events. Such a part class declares the key prefixes in its
`MEMORY_WRITES` attribute and those it reads directly in `MEMORY_READS`, so
the analyzer knows about them.

## The car loop analyzer

`donkey drive --analyze` builds the plan of the car for the given options
without making any part, so it also runs on a computer without the car's
hardware. For every key a part reads it finds the part that wrote the value:

- the last part before it in the loop (read in the same loop),
- else the last part after it (read in the next loop),
- else a part that writes it directly, or the `memory` block,
- else nobody: the input is reported as not written.

Outputs that no part reads are reported as well. The PDF shows the parts in
loop order, one box per part with the keys it reads and writes, and keys no
part writes or reads in red at the left. One arrow joins a writer to each of
its readers: it leaves the writer's box by a straight line to a lane beside
the widest box, bends along the lane and enters the reader's box by a
straight line, so it crosses no box. Links read in the same loop are blue
and run on the right, links read in the next loop are green and run on the
left, and keys written or read directly in memory are purple, on the right.
A part that reads its own output has a small loop on its box. Dashed orange
lines join each resource to the right lane beside each part that uses it.
