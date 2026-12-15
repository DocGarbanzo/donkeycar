"""
The car of donkeycar/templates/arduino_drive.yaml: a physical controller
steers a servo and an ESC on an Arduino.

The Arduino classes were removed from actuator.py as deprecated, so the
car fails to build, as arduino_drive.py fails to import.  The loop is
checked with stand-ins of those classes, which show what the car would
send to the Arduino.
"""
import logging
import os
from unittest import mock

import pytest

from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts import actuator
from donkeycar.parts.controls.device import ControlChange
from donkeycar.tests.drive_harness import (
    controller_factory, load_template_config, run_passes)
from donkeycar.tests.fake_js import FakeInputController

CAR_FILE = os.path.join(TEMPLATES_PATH, 'arduino_drive.yaml')
PARTS = ['controller_events', 'mapper', 'user_steering', 'user_throttle',
         'TogglePilotMode', 'steering', 'throttle']


class FakeArduino:
    def __init__(self, servo_pin, esc_pin):
        self.pins = (servo_pin, esc_pin)


class FakeArdPart:
    """ Keeps the values it is sent and the Arduino it sends them to. """
    def __init__(self, controller, **pulses):
        self.controller = controller
        self.pulses = pulses
        self.received = []

    def run(self, value):
        self.received.append(value)


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    logging.disable(logging.WARNING)
    yield load_template_config(str(tmp_path), CAR_FILE,
                               CONTROLLER_TYPE='xbox')
    logging.disable(logging.NOTSET)


@pytest.fixture
def arduino(monkeypatch):
    for name, made in (('ArduinoFirmata', FakeArduino),
                       ('ArdPWMSteering', FakeArdPart),
                       ('ArdPWMThrottle', FakeArdPart)):
        monkeypatch.setattr(actuator, name, made, raising=False)


@pytest.mark.parametrize('settings', [
    {}, {'CONTROLLER_TYPE': 'MM1'}, {'USE_NETWORKED_JS': True},
    {'USE_JOYSTICK_AS_DEFAULT': False}])
def test_every_input_is_written(cfg, settings):
    for key, value in settings.items():
        setattr(cfg, key, value)
    plan = CarBuilder(cfg, CAR_FILE).plan()
    assert [p.name for p in plan.parts] == PARTS
    assert CarLoopAnalyzer(plan).unwritten_inputs() == []


def test_the_car_does_not_build_without_the_arduino_classes(cfg):
    with pytest.raises(ValueError, match='ArduinoFirmata'):
        CarBuilder(cfg, CAR_FILE).build()


def test_the_gamepad_drives_the_arduino(cfg, arduino):
    """ Both parts share one Arduino; steering and throttle are scaled as
    for any gamepad. """
    pad = FakeInputController()
    with mock.patch(controller_factory(CAR_FILE), return_value=pad):
        vehicle = CarBuilder(cfg, CAR_FILE).build().vehicle
    steering, throttle = [e['part'] for e in vehicle.parts[-2:]]
    run_passes(vehicle, [
        lambda: pad.changes.append(
            ControlChange(None, None, 'left_stick_horz', -0.5)),
        lambda: pad.changes.append(
            ControlChange(None, None, 'right_stick_vert', -1.0))])
    assert steering.controller is throttle.controller
    assert steering.controller.pins == (cfg.STEERING_ARDUINO_PIN,
                                        cfg.THROTTLE_ARDUINO_PIN)
    assert steering.received == [-0.5, -0.5]
    assert throttle.received == [None, cfg.JOYSTICK_MAX_THROTTLE]
