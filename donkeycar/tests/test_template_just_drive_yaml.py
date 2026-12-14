"""
The just_drive car yaml: a constant steering and throttle drive a servo and
an ESC on a PCA9685 board.
"""
import os

import pytest

import donkeycar as dk
from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.transform import ConstantControl
from donkeycar.tests.fake_pins import fake_pca9685  # noqa: F401

CAR_FILE = os.path.join(TEMPLATES_PATH, 'just_drive.yaml')


@pytest.fixture
def cfg(tmp_path):
    cfg = dk.load_config(car_path=str(tmp_path))
    cfg.MAX_LOOPS = 3
    return cfg


def test_every_input_is_written(cfg):
    plan = CarBuilder(cfg, CAR_FILE).plan()
    assert [p.name for p in plan.parts] == \
        ['ConstantControl', 'steering', 'throttle']
    assert CarLoopAnalyzer(plan).unwritten_inputs() == []


def test_constant_control_gives_its_values():
    assert ConstantControl(0.2, 0.3).run() == (0.2, 0.3)


def test_pulses_reach_the_pins(cfg, fake_pca9685):
    cfg.JUST_DRIVE_STEERING = 1.0
    cfg.JUST_DRIVE_THROTTLE = 0.1
    car = CarBuilder(cfg, CAR_FILE).build()
    car.start()
    assert car.vehicle.mem['angle'] == 1.0
    assert car.vehicle.mem['throttle'] == 0.1
    # steering 1.0 is full right; the pin numbers are the PCA9685 channels
    steering = fake_pca9685[cfg.STEERING_CHANNEL].pulses()
    assert steering == [cfg.STEERING_RIGHT_PWM] * 3
    # the ESC gets the stopped pulse when made and when shut down
    stopped, forward = cfg.THROTTLE_STOPPED_PWM, cfg.THROTTLE_FORWARD_PWM
    driving = round(stopped + 0.1 * (forward - stopped))
    throttle = fake_pca9685[cfg.THROTTLE_CHANNEL].pulses()
    assert throttle == [stopped, driving, driving, driving, stopped]
