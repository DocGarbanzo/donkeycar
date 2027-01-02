# Building a car from a car yaml file

A car is described by a yaml file, `car.yaml` in the car folder. It lists the
parts of the vehicle loop in the order they run. The car runs from its folder
with:

```zsh
cd ~/mycar
donkey drive --template car.yaml [car options]
```

`donkey drive --template car.yaml --help` lists the car options, which the
yaml file declares in its `options` block; `--verbose` sets the donkeycar
logger to DEBUG for any car. `donkey drive --template car.yaml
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
central config appended as comments, so all settings are at hand. The
central config of this branch holds the values of the donkey5 car: its
steering and throttle pulses, image size, loop rate and training settings.
Other cars that read these settings, like donkey3 or a PCA9685 car, set
their own pulses in `myconfig.py`.

A car made before the central config still has a `config.py`. Run
`donkey update` in its folder once: it appends the settings of `config.py`
that differ from the central config to `myconfig.py`, keeps both old files as
`*.bak` and removes `config.py`. `donkey drive` refuses to start while a
`config.py` is there. `DATA_PATH` and `MODELS_PATH` move only when they
name another folder than `data` and `models` of the car. A setting that
`config.py` sets inside an `if` or `try` block moves as its value. `donkey
update` stops before it changes a file when a setting cannot move this
way: a value that is no Python literal outside a top level statement, or
a statement that is no literal and also sets a setting of `myconfig.py`.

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

| Old name in donkey5 | New name |
|---|---|
| `STEERING_CHANNEL`, `THROTTLE_CHANNEL` | `PICO_STEERING_GPIO`, `PICO_THROTTLE_GPIO` |
| `STEERING_RC_GPIO`, `THROTTLE_RC_GPIO` | `PICO_STEERING_RC_GPIO`, `PICO_THROTTLE_RC_GPIO` |

`PID_P`, `PID_I` and `PID_D` keep their meaning of the path_follow car;
the old donkey5 pin names keep the PCA9685 channels and pigpio pins of the
other cars. `donkey update` moves these settings under their new names:
from a `config.py` with `SCAN_Y` and `TARGET_PIXEL` (cv_control), with
`ODOMETER_GPIO` or `LAP_TIMER_GPIO` (donkey3, donkey5), or with
`CH3_RC_GPIO` or `BATTERY_GPIO` (donkey5). Where the car's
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
values:                   # derived once, in order, read as val.NAME
  model_type: = opt.type or cfg.DEFAULT_MODEL_TYPE
memory:                   # values in memory before the first loop
  user/mode: user
loop:                     # arguments of Vehicle.start()
  rate_hz: cfg.DRIVE_LOOP_HZ
  max_loop_count: cfg.MAX_LOOPS
parts:                    # the loop, in the order it runs
  - include: common/web_controller.yaml
    enable: not opt.js
  - type: camera.PiCamera
    name: camera
    enable: cfg.CAMERA_TYPE == 'PICAM'
    arguments: {image_w: cfg.IMAGE_W, image_h: cfg.IMAGE_H}
    outputs: [cam/image_array]
    threaded: true
  - type: tub_v2.TubWriter
    name: tub_writer
    arguments:
      base_path: cfg.DATA_PATH
      fields: &tub_fields             # memory key: type of each field
        cam/image_array: image_array
        !if [cfg.HAVE_ODOM, enc/speed]: float
    inputs: *tub_fields               # the keys of the fields
  - type: tub_v2.TubWiper   # gets a member of the part tub_writer
    arguments: {tub: part.tub_writer.tub}
    inputs: [user/wipe]
```

- **type** names what to make: the dotted path of a class, a class method
  that makes the part, like `controls.behaviors.UserSteering.from_config`,
  or a function, like `controls.behaviors.behavior_press`, all documented
  in `donkeycar.parts`. The longest prefix of the path that is a module is
  first looked up in `donkeycar.parts`, so `camera.PiCamera` is
  `donkeycar.parts.camera.PiCamera`. There are no hidden functions: what a
  type does is in its class and docstring. `donkey parts [module]` lists
  the part classes (classes with `run` or `run_threaded`) and the class
  methods that make parts (whose return annotation is their class) by
  type, with their arguments and the first paragraph of their docstring;
  a module that cannot be imported on this computer is listed as such.
  Functions that make parts are not listed.
  Importing a module of `donkeycar.parts` touches no hardware (the Pico
  is opened only when the first Pico pin is made), so `donkey parts`
  can run on the car while another car command drives it.
- **arguments** are the keyword arguments of the class, class method or
  function.
- Before any part is made, the builder calls the class method `check(cfg)`
  of every enabled part whose class has one. It raises to refuse the
  configuration, for example `LineFollower.check` refuses a monochrome
  camera; the error names the car file and the part.
- **name** names the part in the loop, the report and the PDF, and for
  `part.NAME`. A part whose class takes an argument `name`, like an RC
  receiver that writes it into its log messages, gets the part name there,
  unless its arguments give one. This holds whatever the argument means:
  a network part whose `name` is its channel gets the part name as its
  channel, unless its arguments name the channel.
- A string that is a plain lookup, a name and attributes joined by dots,
  is the value it names: `cfg.IMAGE_W` (the configuration), `opt.model`
  (the options of this run), `val.model_type` (the `values` block: values
  derived once from `cfg` and `opt`, so each is written in one place),
  `part.tub_writer.tub` (a part of this car by its `name`, or a member of
  it) and `memory.NAME`. Any other string stays as it is, but see the
  next point for a Python expression without `=`. The values of the
  `memory` block are resolved the same way.
- A string that starts with `=` is a Python expression, for calculations
  like `= 2 * val.loop_hz`; `enable` is always an expression, with or
  without `=`. Expressions see the same names and the vehicle `memory`.
  A Python expression that uses a lookup but does not start with `=`,
  like `2 * val.loop_hz` or `-cfg.STEP`, is an error: without the `=` it
  would stay text. A lookup right after `/`, `:` or a letter and `-`, as
  in `1/cfg.X`, is not found, so that paths and file names stay text.
  The plan finds it, so `--analyze` does too. A path or a URL with a
  lookup name in it, like `data/val.csv`, is no expression and stays text;
  text that is a valid expression is written as a Python string:
  `= 'cfg.yaml and opt.txt'`. The `=` needs no quotes in block style
  (`key: = ...` or `- = ...`); in flow style (`[...]` or `{...}`) a value
  with `,`, `[`, `]`, `{` or `}` must be quoted, so the templates write
  such expressions in block style. In any style, a value with `: ` or ` #`
  must be quoted.
  `enable`, `inputs`, `outputs`, `threaded` and `run_condition` cannot use
  `part`, because they are known before any part is made.
- The pilot part `pilot_loader.Pilot` knows its model: it reads the model
  type and the training settings, like `TRANSFORMATIONS`, from the pilot
  database itself, makes its model from a copy of `cfg` with those
  settings and applies the training transformations to its image; `cfg`
  is not changed. Its argument `inputs` is the same list as its loop
  inputs (a yaml anchor), with every input it could use; it passes
  `car/imu` to the model only if `model.use_imu()` and `lap_pct` only if
  `model.use_lap_pct()`. A car yaml file cannot know the model's inputs
  before the pilot is made, so donkey3, donkey3_bench, donkey5 and
  donkey3_gym make `lap_pct` (web controller sliders) with every model
  whose file name does not contain `imu`, and `car/imu` for those whose
  name does; complete makes `car/imu` only when its model type is
  `imu` by `--type` or `DEFAULT_MODEL_TYPE`, not when only the pilot
  database says `imu`. The pilot gives its model the same image as the
  former yaml `ImageTransformations` part, so the cars have no such part
  in front of the pilot; complete keeps one only for the web page's
  pilot image.
- A dictionary with a `type` key inside the arguments is made as an object
  and passed in, for example a pin inside an actuator:
  `pwm_pin: {type: pins.pwm_pin_by_id, arguments: {pin_id: cfg.PIN}}`.
- The yaml tag `!if [condition, item, ...]` makes list items or mapping
  entries conditional.
  The condition is an expression like `enable`, with or without `=`.
  - As a list item it adds its items only if the condition is true:
    `inputs: [cam/image_array, !if [cfg.HAVE_ODOM, enc/speed]]`.
  - On the key of a mapping entry, with exactly the key as item, the whole
    entry is there only if the condition is true, like a field of a tub:
    `!if [cfg.HAVE_ODOM, enc/speed]: float`. A `!if` on the value of an
    entry is an error, as it would read as a value that is there or not.
  - A yaml anchor on the condition gives it to several entries:
    `!if [&behaviors cfg.TRAIN_BEHAVIORS, behavior/state]: int`, then
    `!if [*behaviors, behavior/label]: str`.
  - A yaml key is one line, so a long condition gets a name in the `values`
    block, like `record_depth` in complete.yaml:
    `!if [val.record_depth, cam/depth_array]: gray16_array`.
  - `!if` keys also work in the `values`, `memory` and `loop` blocks. An
    option, the top level keys and the keys of a part entry (`type`,
    `threaded`, ...) cannot be conditional.
  - A key can have only one `!if` in a mapping, also when two conditions
    could never be true together; write such a choice as a value:
    `x: = 1 if cfg.A else 2`.
  - A part is made conditional by its `enable` key, not by `!if`.
  - The list item `{enable: ..., items: [...]}` of older car yaml files is
    refused with a message; `donkey update --template <name>` copies the
    new files into a car folder.
- A key written twice in one mapping is an error, as yaml would keep only
  the last (keys a merge key `<<` brings in do not count). Mapping keys are
  never resolved, so a lookup or an expression as a key is an error.
- `inputs` and `outputs` are lists of memory keys. A list in them adds its
  keys, and a mapping its keys, in order. So a part gets the same mapping
  as argument and as inputs by a yaml anchor, like the fields of a tub
  writer (`inputs: *tub_fields`), and an expression can give several keys:

  ```yaml
  inputs:
    - = cfg.TELEMETRY_DEFAULT_INPUTS.split(',')
    - *tub_fields
  ```
- **include** inserts the parts of another yaml file. It is
  looked up next to the including file, then in `donkeycar/templates`.
- An unknown key in any entry is an error, which catches typos.

## Shipped car yaml files and includes

`donkeycar/templates/complete.yaml` is the drive command of the complete
template. Its options: `--model PATH` drives with a pilot, `--type TYPE` sets
the model type (default `localizer` with `TRAIN_LOCALIZER`, `behavior` with
`TRAIN_BEHAVIORS`, else `DEFAULT_MODEL_TYPE`), `--js` uses the physical
controller, `--camera single|stereo`, and `--meta 'key:value,key:value'`
adds comma separated tub metadata to `METADATA`.

Groups of parts that several generic car yaml files (`basic`,
`complete`, `simulator`, `cv_control`, `path_follow`, `calibrate`,
`just_drive`) use are in `donkeycar/templates/common`. Each file's
`description` says what it adds, which parts it expects the including car
to have and which car options it reads:

| Include | What it adds |
|---|---|
| `simulator.yaml` | the donkey gym simulator, with `DONKEY_GYM` or the car value `simulator`, which hides the CUDA devices from the pilot with `DONKEY_GYM`; made by `dgym.DonkeyGymEnv.at_host`, which starts a simulator only if none answers at `SIM_HOST` |
| `odometry.yaml` | encoders and pose estimation, with `HAVE_ODOM` |
| `camera.yaml` | the camera of `CAMERA_TYPE`; option `camera` `single` or `stereo` (`single_camera.yaml`, `stereo_camera.yaml`; `stereo` needs `CAMERA_TYPE` `WEBCAM` or `CVCAM`) |
| `imu.yaml` | the IMU, with `HAVE_IMU` |
| `user_controller.yaml` | web controller, web buttons, behavior mapper and, with option `js` or `USE_JOYSTICK_AS_DEFAULT`, the physical controller; the car value `web_image` (default `ui/image_array`) names the image the web page shows |
| `behavior_mapper.yaml` | the part `mapper`, the behavior mapper of the behavior map, which the controller events parts print |
| `controller_events.yaml` | the physical controller publishing its events, without a behavior mapper; `controls.make_input_controller` makes the controller of `CONTROLLER_TYPE`, or of the car value `controller_type` |
| `physical_controller.yaml` | the physical controller without the web controller, writing `user/angle`, `user/throttle` and `user/mode` (basic, simulator) |
| `driving_behaviors.yaml` | the parts the controller's behaviors drive, including `stop_vehicle.yaml` |
| `drivetrain.yaml` | the drivetrain of `DRIVE_TRAIN_TYPE` (`drivetrain_types.yaml`) |
| `pwm_servo_esc.yaml`, `pca9685_servo_esc.yaml` | a steering servo and an ESC on PWM pins (`PWM_STEERING_THROTTLE`, and the servo of `SERVO_HBRIDGE_*`) or on a PCA9685 board (`I2C_SERVO`), as the parts `steering` and `throttle`, which the calibration names to set their pulses; they read the keys of the car values `steering_key` and `throttle_key` (default `steering`, `throttle`) and run threaded unless the car value `servo_esc_threaded` is false |
| `status_led.yaml` | the status LED, with `HAVE_RGB_LED`; expects the value `model_type` |
| `pilot.yaml` | with option `model`, the parts that reload the pilot when its file changes; expects the part `pilot` |
| `publish_camera.yaml` | the camera image as JPEG over TCP, with `PUB_CAMERA_IMAGES` |
| `record_behaviors.yaml` | erasing records; expects the part `tub_writer` |
| `auto_record.yaml` | recording that follows the throttle, with `AUTO_RECORD_ON_THROTTLE` |
| `oled.yaml` | the SSD1306 OLED display, with `USE_SSD1306_128_32` |
| `pid_tuning.yaml` | the behaviors that step the P and D gains of a PID controller; expects a part `pilot` that keeps its PID controller as `pid`, and the values `pid_p_delta` and `pid_d_delta` |

An include reads a car option that a car file may not declare with
`getattr(opt, 'name', default)`, so the car file declares only the options
it wants on its command line.  In the same way an include reads a value
that only some car files set in their `values` block with
`getattr(val, 'name', default)`: `basic.yaml` sets `controller_type` to
`pigpio_rc` with `USE_RC`, so the controller events parts get the RC
receiver, and `simulator.yaml` sets `simulator` to true, so `simulator.yaml` of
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

The donkey3 and donkey5 files use no includes: each file holds the full
car, so it can be read on its own.

The template `arduino_drive` was removed: the Arduino classes it drove are
no longer in `actuator.py`. The Python car templates (`<name>.py` with
`cfg_<name>.py`, run as `manage.py`) were removed as well; every car is a
car yaml file.

## Parts talk through memory only

Parts exchange data only through vehicle memory: what a part reads is in its
`inputs` and `run_condition`, what it writes is in its `outputs`. A part can
also get another part, or a member of one, as an argument: the plain lookup
`part.NAME` names the part with that `name`. So a tub wiper gets the tub of the
tub writer, `part.tub_writer.tub`, and a part that reloads the pilot gets the
model of the pilot, `part.pilot.model`. An object that is not a loop part lives
inside the part that owns it, as a nested object of its arguments, and other
parts reach it through that part, like the PID controller the PID tuning
behaviors adjust, `part.pilot.pid`. The loop report and the PDF list which
parts get which part, so every link that does not go through memory is visible.
Parts are made in loop order, except that a part is made after the parts it
gets; they run in loop order.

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

Outputs that no part reads are reported as well. The PDF is drawn with
graphviz, whose programs `dot` and `neato` must be installed
(`brew install graphviz`, `sudo apt install graphviz`; newer Debian and
Ubuntu need `libgvplugin-neato-layout8` as well). It shows one box
per part in loop order, from the top. One arrow joins the part that writes
keys to each part that reads them, with the keys as its label: blue when
read in the same loop, green when read in the next loop, purple when
written or read directly in memory and grey from the memory set before the
loop. A dashed orange arrow joins a part to each part that gets it as an
argument. Red boxes beside a part list its keys that no part writes (left)
or reads (right).

The graph is laid out by `dot` several times, with other gaps between
boxes and other orders of the arrows (`NODESEPS` and `SEEDS` in
`donkeycar/assembly/loop_graph/__init__.py`); the layout in which arrows
run along each other the least, then the narrowest, is kept. Then these
rules hold:

- A label sits to the left of its arrow, just before the line, or above a
  line that runs sideways: a label belongs to the arrow that starts just
  right of its end. A label is placed where it covers no box and no other
  label; only if no such spot is found near its arrow it does.
- Arrows that leave a part together, or arrows of different colours that
  reach the same part, have their ends moved apart along the side of the
  box; the moved ends stay on the side, 4 pt or more from its corners.
- Two arrows of one colour that leave or reach the same part and cross
  exchange their pieces up to the crossing, so they join the same parts
  but do not cross, as long as each label stays with its arrow.
