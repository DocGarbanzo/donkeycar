# Plan: car yaml files use only parts (no `fn.`, no creators)

## Status

- Opened 2026-12-21. Why: the user wants a car yaml file that a robot
  builder can read without knowing hidden Python functions. A car yaml file
  is a list of parts; the framework (parts, part factory, vehicle, memory)
  provides every building block as a documented class or function in
  `donkeycar.parts`. The `fn.` plan functions and the registered creator
  names in `donkeycar/assembly/creators.py` hide logic and must go.
- Branch: `car_yaml` (PR DocGarbanzo/donkeycar#30 into `dev`). Push only to
  the remote `docgarbanzo`; never push to `autorope`.
- "Run the plan" means: run the unchecked steps below in order, check each
  off in this file when its verification passed, commit each step through
  the gate (test-enforcer, then code-architect until it approves; see
  `~/.claude/CLAUDE.md`), push to `docgarbanzo car_yaml`, and go on. Decide
  by the decision rules of each step; never stop to ask about a result.
- Stop conditions, only these: the plan is finished; the same step failed
  twice for the same cause; a fault needs a person (a password, a login, a
  prompt, or step 10, which needs the user at the car).
- Run tests, the loop analysis and PDFs on this Mac (MacBlack), never on
  the Pi `hyper.local`. The Pi is only used in step 10, to start a car
  command for a hardware test. Never install packages on the Pi.
- Reply to the user in short messages, one thing at a time.

## Read first

- `CLAUDE.md` (project): environment (`source ~/.venvs/donkeycar/bin/activate`),
  remotes, testing rules (exact values, real workflows).
- `~/.claude/CLAUDE.md`: coding rules (80 columns, no nesting, no
  duplication, scripts hold no logic), review and test gates, no coined
  words.
- `docs/car_yaml.md`: the car yaml format as it is now (options, values,
  memory, loop, parts, includes, plain lookups, `part.NAME`, the loop
  analyzer and its PDF).
- `donkeycar/assembly/builder.py`: plan and build of a car; expressions see
  `cfg`, `opt`, `val`, `memory`, `part`, `fn`.
- `donkeycar/assembly/factory.py`: `resolve_type`, `make`, `part_class`,
  `takes_argument`, the `CREATORS` and `PLAN_FUNCTIONS` registries.
- `donkeycar/assembly/creators.py`: every creator and plan function to
  remove.
- `donkeycar/assembly/analyzer.py`: reads `MEMORY_WRITES`/`MEMORY_READS`
  through `factory.part_class`.
- `donkeycar/pipeline/database.py:149` `update_config_from_database`: the
  pilot database lookup that today writes training settings into `cfg`.
- `donkeycar/parts/pilot_loader.py`: `check_model_path`, `load_pilot`,
  `PilotReloader`.
- `donkeycar/templates/donkey5.yaml`, `donkey3.yaml`: the user's cars
  (each file holds the full car, no includes, by the user's decision).

## Context (decisions and facts not in the code)

- User decisions, all 2026-12-21, already done on `car_yaml`:
  - no `resources` section; a part gets another part or a member as
    `part.NAME` / `part.NAME.attr` (commit 565aad05);
  - plain lookups `cfg.X`, `opt.X`, `val.X`, `part.X` need no `=`; `=`
    only for calculations;
  - donkey3 and donkey5 files hold the full car, no includes (commit
    29085911); generic templates (basic, complete, simulator, cv_control,
    path_follow, calibrate, just_drive) keep their includes for now;
  - a part with `name` whose class takes an argument `name` gets the part
    name there (commit 03d7864e);
  - `options`, `values`, `memory`, `loop`, `parts` are the agreed design;
    `values` are constants computed once per run; `memory` sets keys
    before the first loop; `&anchor`/`*alias` are standard yaml and stay;
  - `--verbose` is a general option of `donkey drive`;
  - keep `type: linear` as the fallback model type of donkey5;
  - the LED colour of mode 1 is `(1, 0.4, 0)`.
- The user's verdict on `fn.` (2026-12-21): "any mysterious functions that
  no-one knows where they are and what they do, shouldn't be there". The
  user agreed to these six points:
  1. No `fn.` and no creators. Every `type` is a documented class (or a
     class method or function) in `donkeycar.parts`. Arguments are
     literals or plain lookups; `=` stays only for simple conditions in
     `enable` and `values`.
  2. The pilot part knows its own model: it reads type and training
     settings from the pilot database itself and applies its training
     transformations itself. `cfg` is no longer changed (the user: "this
     is a concept we need to re-think").
  3. The pilot takes the inputs it needs: the yaml lists every input the
     pilot could use; the part uses what its model reads.
  4. Checks belong to the class: a part class may have a class method
     `check(cfg)`; the builder calls it for every enabled part before any
     part is made.
  5. Small helpers move into their parts (the simulator reads the log
     level itself; creators become constructors or class methods).
  6. A command `donkey parts` lists the part classes with their arguments
     and docstrings (the user's 2022 branch `part_factory` had a
     `Creatable` registry with docstrings for this).
- What `fn.` and creators do today (`grep -rn "fn\." donkeycar/templates`):
  - `fn.pilot_type(cfg, opt.model, opt.type)` in donkey3, donkey3_bench,
    donkey3_gym, donkey5: calls `update_config_from_database`, which
    overwrites `TRANSFORMATIONS`, `POST_TRANSFORMATIONS`, `ROI_CROP_*`,
    `SEQUENCE_LENGTH` in `cfg` and returns the stored type (with a
    `tflite_`/`tensorrt_` prefix by file extension).
  - `fn.pilot_uses_lap_pct(cfg, val.model_type)` in donkey3, donkey3_bench,
    donkey3_gym (value `lap_pct`), donkey5: enables the LocalWebController
    and SliderSorter that make `lap_pct`, and the `lap_pct` pilot input.
  - `fn.check_colour_camera(cfg)` (cv_control values), wraps
    `line_follower.check_colour_camera`; `fn.check_pose_settings(cfg)`
    (path_follow values), wraps `mighty.check_pose_settings`.
  - `fn.donkeycar_log_level()` in donkey3_gym: `GYM_CONF` log level.
  - Creators: `controller_steering`, `controller_throttle`,
    `behavior_press`, `stop_vehicle_gesture`, `pilot`, `plotter`,
    `donkey_gym`, `cv_controller` (requires the controller to keep `.pid`),
    `t265`.
- The old Python `donkey5.py` also called `update_config_from_database`
  before making its pilot (dev branch, line 170), so the behaviour is old;
  only its place is wrong.
- `donkey drive --analyze` prints the loop report and writes the PDF; it
  must keep working without hardware.

## Steps

### 1. [x] Record the baseline

Goal: a stored record of what every shipped car builds today, to compare
after each step.

- Files: none in the repository; write into this session's scratchpad.
- [x] Write a small script (scratchpad) that, for every
  `donkeycar/templates/*.yaml`, plans the car for these option sets: the
  defaults; each boolean option flipped alone; all flipped; and each of
  these again with `model='models/pilot_1.tflite'` when the file has a
  `model` option. For each plan store the part names, `inputs`, `outputs`,
  `threaded`, `run_condition` and `uses` in loop order, and the
  `CarLoopAnalyzer(plan).report()` text. Use a temporary car folder with an
  empty `myconfig.py` (`dk.load_config(car_path=tmp)`).
- [x] Store the result as `plans_before.json`; it should hold 71 plans and
  0 errors (the count of the last run in the earlier session).
- Verify: the script runs without errors.
- Runs in: main agent (short).

### 2. [x] Dotted paths to class methods; part classes of factories

Goal: a yaml `type` can name `module.Class.method` (a class method that
makes the part), so creators can become class methods of their classes.

- Files: `donkeycar/assembly/factory.py`, tests in
  `donkeycar/tests/test_car_builder_gaps.py` or a new
  `donkeycar/tests/test_factory.py`.
- [x] Tests first: `resolve_type('controls.behaviors.UserSteering.from_config')`
  gives the class method; `part_class` of it is `UserSteering` (from the
  bound method's `__self__`); an unknown attribute names the missing
  attribute in its error.
- [x] Resolve a dotted path by importing the longest module prefix (first
  under `donkeycar.parts`, then top level) and getting the remaining
  attributes in turn.
- Verify: new tests pass; the full suite (without `test_train.py`)
  passes.
- Gate: test-enforcer, code-architect. Runs in: main agent.

### 3. [x] Class checks before any part is made

Goal: replace `fn.check_colour_camera` and `fn.check_pose_settings` by a
class method `check(cfg)` that the builder calls during `plan()`.

- Files: `builder.py`, `factory.py` (a helper that finds the class of a
  type, already `part_class`), `parts/line_follower.py`, `parts/mighty.py`
  or the part class that owns the pose check, `templates/cv_control.yaml`,
  `templates/path_follow.yaml`, tests.
- [x] Tests first: a part class with `check(cfg)` that raises makes
  `plan()` raise with the car file and part name in the message, before
  any part is made; a disabled part's check is not called; the existing
  tests `test_template_cv_control_yaml.py::test_the_mighty_is_refused_before_connecting`
  and `test_path_follow_mighty_yaml.py::test_the_retired_gps_source_fails_before_any_hardware`
  keep passing (adapt only their expected message prefix).
- [x] The colour check becomes `LineFollower.check(cfg)` (it only concerns
  the LineFollower class; `colour_camera_error` already looks at
  `CV_CONTROLLER_CLASS`). The cv controller of cv_control is made by
  `line_follower`-module code (step 4), so the check runs for the class
  the config names.
- [x] The pose check: put it on a class that is enabled in every
  configuration where the old `values` entry ran (it ran always in
  path_follow). Decision rule: if no single part class is enabled in every
  path_follow configuration, put it on `path.CsvThrottlePath` (the path
  part, always enabled) and say so in its docstring.
- [x] Remove the `colour_camera` and `pose_settings` values.
- Verify: tests pass; the plans equal the baseline (step 1).
- Gate: test-enforcer, code-architect. Runs in: main agent.

### 4. [x] Creators become documented class methods or functions in `donkeycar.parts`

Goal: no registered creator names; every `type` is a dotted path.

- Files: `assembly/creators.py` (removed at the end of step 6),
  `parts/controls/behaviors.py`, `parts/plot.py`, `parts/dgym.py`,
  `parts/line_follower.py` (or a cv module), `parts/realsense2.py`,
  `parts/pilot_loader.py` (pilot handled in step 5), all templates that
  use these names, tests.
- [x] Map, each with a docstring that says what it reads from `cfg`:
  - `controller_steering` -> `controls.behaviors.UserSteering.from_config`
  - `controller_throttle` -> `controls.behaviors.UserThrottle.from_config`
  - `stop_vehicle_gesture` -> `controls.behaviors.StopVehicleGesture.from_config`
  - `behavior_press` -> a function in `parts/controls` (it returns
    `AxisButton` or `Pipe`), e.g. `controls.behaviors.behavior_press`
  - `plotter` -> `plot.Plotter` taking `names` (change its signature or
    add a class method; keep `Plotter('a', 'b')` working for old callers)
  - `donkey_gym` -> a function or class method in `parts/dgym.py` that
    keeps the SIM_HOST check, `hide_cuda` and the loop rate check
  - `cv_controller` -> a function in `parts/line_follower.py` (or a new
    `parts/cv_controller.py`) that makes `CV_CONTROLLER_CLASS` and keeps
    the requirement that the controller keeps its PID as `.pid`
  - `t265` -> `realsense2.RS_T265.from_config`
- [x] Update every template and include that names them
  (`grep -rn "type: [a-z_]*$" donkeycar/templates`).
- [x] The loop analyzer must still find `MEMORY_WRITES`/`MEMORY_READS`:
  check `part_class` for every new type; a function that can return two
  classes gives `None`, which is right only if neither class declares
  memory prefixes (`AxisButton`, `Pipe` do not).
- Verify: plans and analyzer reports equal the baseline except for the
  changed `type` strings; full suite passes.
- Gate: test-enforcer, code-architect. Runs in: main agent.

### 5. [x] The pilot part knows its model and takes the inputs it needs

Goal: remove `fn.pilot_type` and `fn.pilot_uses_lap_pct`; `cfg` is never
changed by the pilot database.

- Files: a pilot part class in `donkeycar/parts` (e.g. new
  `parts/pilot_loader.py` with class `Pilot`), `pipeline/database.py`,
  `parts/pilot_loader.py`, templates donkey3, donkey3_bench, donkey3_gym,
  donkey5, basic, complete, simulator, square, includes `common/pilot.yaml`,
  tests (`test_template_donkey3_yaml.py`, `test_template_donkey5_yaml.py`,
  `test_template_complete_yaml.py`, `test_template_basic_yaml.py`,
  `test_template_simulator_yaml.py`, `test_pilot_loader.py`,
  `test_database.py`).
- [x] Tests first, with a real pilot database entry made by the test
  (`donkeycar/tests/yaml_car_fakes.py` has `add_model`):
  - the pilot's model type comes from the database entry, else from the
    `model_type` argument (`linear` default in donkey5);
  - the training `TRANSFORMATIONS` of the database entry are applied to
    the image inside the pilot, and `cfg` is unchanged after building
    the car (compare `cfg.TRANSFORMATIONS` before and after);
  - a lap pilot (`use_lap_pct()` true) gets `lap_pct`, an imu pilot gets
    `car/imu`, a plain pilot gets only the image, from the same yaml
    input list;
  - the model reloaders (`keras_2.ModelLoader`, `PilotReloader`) still
    reload the model of the pilot part (`part.pilot`).
- [x] The pilot part takes `cfg`, `model_path`, `model_type` and `inputs`
  (the same list as its loop inputs, given with a yaml anchor like the tub
  writer's) and passes to the model the image and the inputs its model
  reads. It builds the model from a copy of `cfg` with the training
  settings of the database entry; it applies the training transformations
  to its image itself.
- [x] Decision rule for the parts that produce `lap_pct` (LocalWebController
  and SliderSorter in donkey3, donkey3_bench, donkey5; the `lap_pct`
  value in donkey3_gym): the yaml cannot know the model's inputs before
  the pilot is made, so with a model whose file name does not contain
  `imu` these parts are always enabled. Adopt this; record in the step's
  commit message that donkey5/donkey3 now start the web controller with
  every non-imu pilot.
- [x] Decision rule for the image transformations that feed a pilot in the
  yaml (the `image_transformations.ImageTransformations` parts of donkey3,
  donkey3_bench and donkey5; in complete the part that writes
  `cam/image_array_trans`): remove
  them where the pilot now transforms itself, if a test shows the pilot
  output for a fixed image and model is the same as through the old
  part; if the outputs differ, keep the yaml part, give the pilot the
  transformed image, and write why into the pilot's docstring.
- [x] Remove `fn.pilot_type`, `fn.pilot_uses_lap_pct`,
  `update_config_from_database` writing into `cfg` (keep a function that
  returns the entry's type and settings without changing `cfg`), and the
  `model_type` values in the templates where nothing else reads them.
- Verify: plans equal the baseline except the decided changes (listed in
  the commit message); `pytest donkeycar/tests/test_train.py` passes
  (slow, about 4 minutes); full suite passes.
- Gate: test-enforcer, code-architect. Runs in: main agent; the
  test-enforcer may run in a subagent as usual.

### 6. [x] The simulator reads the log level; remove `fn` and the registries

Goal: no `fn` name in expressions; `creators.py`, `CREATORS`,
`PLAN_FUNCTIONS`, `@creator`, `@plan_function` are gone.

- Files: `parts/dgym.py` (or the step 4 gym function), `templates/donkey3_gym.yaml`,
  `assembly/builder.py`, `assembly/factory.py`, `assembly/creators.py`
  (delete), `docs/car_yaml.md`, tests.
- [x] Tests first: the gym part gets the donkeycar logger level in its
  `conf` without a yaml expression; an expression `fn.x` is an error
  ("name 'fn' is not defined" in the builder's message).
- [x] donkey3_gym passes `conf: cfg.GYM_CONF`; the gym code adds
  `log_level=logging.getLogger('donkeycar').getEffectiveLevel()`.
- [x] Remove `fn` from `CarBuilder.names`, the registries and decorators,
  and `creators.py`.
- Verify: `grep -rn "fn\.\|@creator\|plan_function\|CREATORS" donkeycar`
  finds nothing outside tests that check the error; plans equal the
  baseline after step 5; full suite passes.
- Gate: test-enforcer, code-architect. Runs in: main agent.

### 7. [x] `donkey parts`: list the building blocks

Goal: a robot builder can see every part class with its arguments and
docstring.

- Files: `donkeycar/management/base.py` (command only parses arguments),
  a module in `donkeycar/assembly` or `donkeycar/parts` with the logic,
  `docs/car_yaml.md`, `CLAUDE.md` (Application Commands), tests.
- [x] Tests first: the listing contains `camera.PiCamera` with its
  argument names and the first line of its docstring; `donkey parts
  camera` lists only the classes of `donkeycar.parts.camera`; a module
  that cannot be imported on this computer is listed as not importable,
  not an error.
- [x] A part class is a class in `donkeycar.parts` with a `run` or
  `run_threaded` method; also list the class methods that make parts
  (from step 4).
- Verify: tests pass; `donkey parts actuator` prints readable output.
- Gate: test-enforcer, code-architect. Runs in: main agent.

### 8. [x] Small cleanup from the reviews

- Files: `parts/controls/factory.py`.
- [x] `make_input_controller` repeats the strings `'pigpio_rc'` and
  `'MM1'` that `RC_RECEIVER_TYPES` lists; use one source for them.
- Verify: `test_rc_template_wiring.py`, `test_basic_rc.py` pass.
- Gate: test-enforcer, code-architect. Runs in: main agent.

### 9. [x] Final verification and docs

- [x] `docs/car_yaml.md`: no `fn.`, no creators; describe `type` as a
  dotted path to a class, class method or function in `donkeycar.parts`,
  the `check(cfg)` hook, the pilot part, `donkey parts`.
- [x] Full suite including `test_train.py` passes.
- [x] Write the PDFs of donkey5 (`car.yaml`) and complete on the Mac
  (`donkey createcar --path <tmp> --template donkey5`, then `donkey drive
  --template car.yaml --analyze car.pdf` in it) and look at them: boxes,
  arrows and the dashed used-by links as before.
- [ ] (Ubuntu green for every commit; macOS green up to be3402b5, then
  GitHub cancelled it twice without a runner, see the run report)
  Push; check GitHub CI on `car_yaml` is green on macOS and Ubuntu
  (`gh run list -R DocGarbanzo/donkeycar --branch car_yaml`). A macOS job
  that GitHub cancels after 15 minutes without a runner (job JSON has no
  `runner_name` and no steps) is not a failure of the code: rerun it
  (`gh run rerun <id> --failed`).
- [x] Update the memory file `project_car_yaml_builder.md` with the new
  state.
- Gate: test-enforcer, code-architect. Runs in: main agent.

### 10. [ ] Hardware test on the Pi (needs the user at the car)

- The Pi `hyper.local` has a separate checkout `~/projects/donkeycar_yaml`
  (worktree of branch `car_yaml`) and the test car folder `~/yamlcar`;
  `~/mycar` and `~/projects/donkeycar` must not be changed. Start car
  commands with
  `cd ~/yamlcar && PYTHONPATH=~/projects/donkeycar_yaml ~/env/bin/donkey drive --template <file>.yaml`;
  for a background start use the helper `/tmp/yamlcar_run.py` (recreate
  after a reboot: it resets SIGINT to the default and execs `donkey` with
  that PYTHONPATH, so Ctrl-C/`kill -INT` stops the car cleanly). Never send
  `poweroff`: the Pi is in a case and then needs its button.
- [ ] `git pull --ff-only docgarbanzo car_yaml` in
  `~/projects/donkeycar_yaml`, then `donkey update --template donkey5` in
  `~/yamlcar` (with the PYTHONPATH above).
- [ ] Ask the user to be at the car (car on stands, ESC unplugged), then
  test in this order, one at a time, short messages: `pulsein.yaml`,
  `pwm.yaml`, then `car.yaml --web` again (RC steering, throttle,
  channel 3 wipe; records in `~/yamlcar/data`).
- Already passed on 2026-12-20/21 with the code before this plan:
  `car.yaml --web` (RC steering and throttle -1..1, channel 3 wiped 4 x 40
  records, camera, IMU, voltage, odometer 35 ticks / 0.47 m),
  `stream.yaml`, `calibrate.yaml` and `led.yaml` (run by the user).
- Runs in: main agent. This step needs the user; the plan ends here.

## Not in this plan

- Removing the includes of the generic templates (basic, complete,
  simulator, cv_control, path_follow, calibrate, just_drive): the user
  asked only for donkey3 and donkey5; they asked whether those templates
  shared Python code and were told that complete, cv_control and
  path_follow did, basic did not. No decision yet.
- Giving the tub writer its loop `inputs` automatically: the user said
  this is rare; the yaml anchor stays.
- Installing `networkx` on the Pi: analysis runs on the Mac.
- Merging PR #30: the user merges.
