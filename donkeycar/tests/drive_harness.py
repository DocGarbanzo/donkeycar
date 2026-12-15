#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Runs a car with a scripted controller and a recording drivetrain, so a test
can see what reaches the wheels.  The car is a Python template's real
drive(), or a car yaml file built by CarBuilder; tests run both, to show
the yaml car drives as the template did.

Not named test_*.py: this is the fixture, not tests of its own.

Checking memory at the end of a pass is not enough.  A value can be right
there and still never reach the drivetrain, because the part that wrote it
ran after the drivetrain did -- and the next pass begins with the web
controller writing over it.  That is how a physical controller came to
drive nothing on this branch while every test passed.
"""

import os
from collections.abc import Callable, Iterator, Sequence
from contextlib import ExitStack, contextmanager
from typing import Any
from unittest import mock

import donkeycar as dk
from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder, CarPlan
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.controls.events import InputControllerEvents
from donkeycar.parts.controls.web import WebButtonController
from donkeycar.parts.tub_v2 import TubWriter
from donkeycar.tests.setup import custom_template

#: What a step does before its pass: feed the controller, press a button.
Step = Callable[[], None]

#: The car yaml file of the complete template.
COMPLETE_YAML = os.path.join(TEMPLATES_PATH, 'complete.yaml')


def is_car_yaml(template: Any) -> bool:
    """ True if the template is a car yaml file rather than a module. """
    return isinstance(template, str) and template.endswith('.yaml')


def controller_factory(template: Any) -> str:
    """
    Where a test patches the gamepad factory: in complete.py, whose
    add_user_controller every Python template calls, or in
    donkeycar.parts.controls, where a car yaml file makes it from.
    """
    if is_car_yaml(template):
        return 'donkeycar.parts.controls.get_input_controller'
    return 'donkeycar.templates.complete.get_input_controller'


class RecordingDrivetrain:
    """
    Stands in for the drivetrain, keeping what it was asked to do.
    """

    def __init__(self) -> None:
        self.received: list[tuple[float, float]] = []

    def run(self, steering: float, throttle: float) -> None:
        self.received.append((steering, throttle))


def load_template_config(
    car_dir: str, template: str = 'complete', **myconfig: Any
) -> Any:
    """
    A shipped template's configuration in a new car directory, with a mock
    camera and the given overrides, as a user's myconfig.py would set them.
    A Python template gets the config.py it creates in the car directory;
    a car yaml file gets the central config.

    Use a fresh directory per car: a tub left behind by one template
    refuses to open for another that records different fields.
    """
    if not is_car_yaml(template):
        custom_template(car_dir, template=template)
    os.makedirs(os.path.join(car_dir, 'data'), exist_ok=True)
    settings = {'CAMERA_TYPE': 'MOCK', 'DRIVE_TRAIN_TYPE': 'MOCK',
                'USE_SSD1306_128_32': False, 'USE_JOYSTICK_AS_DEFAULT': True}
    settings.update(myconfig)
    with open(os.path.join(car_dir, 'myconfig.py'), 'w') as f:
        for key, value in settings.items():
            f.write(f'{key} = {value!r}\n')
    return dk.load_config(os.path.join(car_dir, 'config.py'),
                          car_path=car_dir)


def parts_of(vehicle: Any) -> list[Any]:
    """ The parts of a vehicle, in the order they run. """
    return [entry['part'] for entry in vehicle.parts]


def run_passes(vehicle: Any, steps: Sequence[Step],
               on_start: Callable[[list[Any]], None] | None = None
               ) -> list[Any]:
    """
    Run the vehicle for one pass per step, as Vehicle.start() would, and
    hand back its parts in the order they run.

    Each step runs before its pass, and the controller's event pump is
    stepped by hand in place of its thread, so the test is deterministic.
    The loop ends early when a part stops the vehicle or writes user/stop,
    as the real loop does.
    """
    parts = parts_of(vehicle)
    # the physical controller's pump only: the web buttons' poll blocks on
    # its queue for a timeout, which costs real time on every call
    pumps = [p for p in parts if isinstance(p, InputControllerEvents)
             and not isinstance(p._controller, WebButtonController)]
    for pump in pumps:
        assert pump._controller.init()
        pump._ready()  # as its thread does once the device is found
    if on_start is not None:
        on_start(parts)
    vehicle.on = True
    for step in steps:
        if not vehicle.on or vehicle.mem.get(['user/stop'])[0]:
            break  # something stopped the vehicle, as the real loop would
        step()
        for pump in pumps:
            for _ in range(4):  # one poll per channel, and one to spare
                pump.poll()
        vehicle.update_parts()
    return parts


@contextmanager
def driving(
    template: Any,
    cfg: Any,
    steps: Sequence[Step],
    patches: Sequence[Any] = (),
    on_start: Callable[[list[Any]], None] | None = None,
) -> Iterator[tuple[RecordingDrivetrain, list[Any]]]:
    """
    Run the car of a template for one pass per step, then hand back the
    drivetrain and the vehicle's parts in the order they run.

    template is a Python template module, whose drive(cfg) is run, or the
    path of a car yaml file, which is built with its default options.
    patches are further context managers, for swapping in a fake device.
    on_start is given the parts once the vehicle is built, before the first
    pass, for a test that needs to reach one of them.
    """
    drivetrain = RecordingDrivetrain()
    parts: list[Any] = []
    with ExitStack() as stack:
        for patch in patches:
            stack.enter_context(patch)
        drive = drive_yaml if is_car_yaml(template) else drive_template
        parts += drive(template, cfg, drivetrain, steps, on_start)
        try:
            yield drivetrain, parts
        finally:
            close_tubs(parts)


def close_tubs(parts: Sequence[Any]) -> None:
    """
    Close the tub writers among the parts.  A test vehicle is never
    stopped, so its tubs are closed here: the next run in the same car
    opens a new session.
    """
    for part in parts:
        if isinstance(part, TubWriter):
            part.close()


def set_web_mode(parts: Sequence[Any], mode: str = 'local') -> None:
    """ Switch the drive mode on the web page, as a user clicking it. """
    from donkeycar.parts.web_controller.web import LocalWebController
    web = next(p for p in parts if isinstance(p, LocalWebController))
    web.mode = mode


def central_config(car_dir: Any, **settings: Any) -> Any:
    """ The central config for a car in car_dir, with the settings. """
    cfg = dk.load_config(os.path.join(car_dir, 'config.py'),
                         car_path=str(car_dir))
    for key, value in settings.items():
        setattr(cfg, key, value)
    return cfg


def plan_yaml(car_file: str, car_dir: Any,
              options: dict[str, Any] | None = None,
              **settings: Any) -> CarPlan:
    """ The plan of a car yaml file with the central config and the
    settings, for the options. """
    cfg = central_config(car_dir, **settings)
    return CarBuilder(cfg, car_file, options or {}).plan()


def unwritten(plan: CarPlan) -> list[tuple[str, str]]:
    """ The (part, key) of each input that no part of the plan writes. """
    return [(link.reader, link.key)
            for link in CarLoopAnalyzer(plan).unwritten_inputs()]


def drive_template(template: Any, cfg: Any, drivetrain: RecordingDrivetrain,
                   steps: Sequence[Step],
                   on_start: Callable[[list[Any]], None] | None
                   ) -> list[Any]:
    """ Run a Python template's drive() with the recording drivetrain. """
    parts: list[Any] = []

    def add_drivetrain(V: Any, cfg: Any) -> None:
        V.add(drivetrain, inputs=['steering', 'throttle'])

    def start(self: Any, rate_hz: float = 10, max_loop_count: Any = None,
              verbose: bool = False) -> None:
        parts.extend(run_passes(self, steps, on_start))

    with mock.patch.object(template, 'add_drivetrain', add_drivetrain), \
            mock.patch.object(dk.vehicle.Vehicle, 'start', start):
        template.drive(cfg=cfg)
    return parts


def drive_yaml(car_file: str, cfg: Any, drivetrain: RecordingDrivetrain,
               steps: Sequence[Step],
               on_start: Callable[[list[Any]], None] | None) -> list[Any]:
    """ Build the car of a car yaml file with build_yaml and run it. """
    return run_passes(build_yaml(car_file, cfg, drivetrain), steps, on_start)


def build_yaml(car_file: str, cfg: Any, drivetrain: RecordingDrivetrain,
               pad: Any = None) -> Any:
    """
    Build the vehicle of a car yaml file with the recording drivetrain in
    place of a VESC, a drivetrain of one part that reads steering and
    throttle, and with a pad given, that pad as the physical controller,
    for a test that drives it with run_passes itself.
    """
    with ExitStack() as stack:
        stack.enter_context(mock.patch.object(cfg, 'DRIVE_TRAIN_TYPE',
                                              'VESC'))
        stack.enter_context(mock.patch('donkeycar.parts.actuator.VESC',
                                       lambda **settings: drivetrain))
        if pad is not None:
            stack.enter_context(mock.patch(controller_factory(car_file),
                                           return_value=pad))
        return CarBuilder(cfg, car_file).build().vehicle


def part_index(parts: Sequence[Any], part_type: type) -> int:
    """
    Where the first part of a type runs in the loop.
    """
    for index, part in enumerate(parts):
        if isinstance(part, part_type):
            return index
    raise AssertionError(f'no {part_type.__name__} in the vehicle')
