"""
The calibrate car yaml: the web controller drives the car and its calibrate
page sets the pulses of the drive train while the car runs.
"""
import json
import os
from types import SimpleNamespace

import pytest

import donkeycar as dk
from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.web_controller.web import WebSocketCalibrateAPI
from donkeycar.tests.fake_pins import fake_pca9685  # noqa: F401

CAR_FILE = os.path.join(TEMPLATES_PATH, 'calibrate.yaml')
# the web page has no camera and the car records nothing
UNWRITTEN = ['cam/image_array', 'tub/num_records']
SERVO_PARTS = ['web_controller', 'ThrottleFilter', 'steering', 'throttle']


@pytest.fixture
def cfg(tmp_path):
    cfg = dk.load_config(car_path=str(tmp_path))
    cfg.WEB_CONTROL_PORT = 0
    cfg.DRIVE_LOOP_HZ = 20
    return cfg


def use_drive_train(cfg, drive_train_type, gym=False):
    cfg.DRIVE_TRAIN_TYPE = drive_train_type
    cfg.DONKEY_GYM = gym


SERVO_USERS = {'steering': ['web_controller'],
               'throttle': ['web_controller']}


@pytest.mark.parametrize('drive_train_type, gym, parts, users', [
    ('PWM_STEERING_THROTTLE', False, SERVO_PARTS, SERVO_USERS),
    ('I2C_SERVO', False, SERVO_PARTS, SERVO_USERS),
    ('MM1', False, ['web_controller', 'ThrottleFilter', 'drive_train'],
     {'drive_train': ['web_controller']}),
    ('MOCK', False, ['web_controller', 'ThrottleFilter'], {}),
    ('SERVO_HBRIDGE_2PIN', False, ['web_controller', 'ThrottleFilter'], {}),
    ('PWM_STEERING_THROTTLE', True, ['web_controller', 'ThrottleFilter'],
     {})])
def test_plan_per_drive_train(cfg, drive_train_type, gym, parts, users):
    use_drive_train(cfg, drive_train_type, gym)
    plan = CarBuilder(cfg, CAR_FILE).plan()
    assert [p.name for p in plan.parts] == parts
    links = CarLoopAnalyzer(plan).unwritten_inputs()
    assert sorted(link.key for link in links) == UNWRITTEN
    # the web controller gets the drive train parts that the loop drives
    assert plan.part_users() == users


def test_the_mm1_drive_train_is_a_robohat_driver_part(cfg):
    use_drive_train(cfg, 'MM1')
    plan = CarBuilder(cfg, CAR_FILE).plan()
    (drive_train,) = [p for p in plan.parts if p.name == 'drive_train']
    assert drive_train.entry['type'] == 'robohat.RoboHATDriver'


def web_controller(car):
    return next(p['part'] for p in car.vehicle.parts
                if p['name'] == 'web_controller')


def pin_number(pin_id):
    """ The pin number of a pin id like PCA9685.1:40.1. """
    return int(pin_id.rpartition('.')[2])


def calibrate_page_sends(controller, data):
    """ Hand a message of the calibrate page to its websocket handler. """
    handler = SimpleNamespace(application=controller)
    WebSocketCalibrateAPI.on_message(handler, json.dumps(data))


def test_calibrate_page_sets_the_pulses_of_the_running_car(cfg,
                                                           fake_pca9685):
    cfg.MAX_LOOPS = 5
    use_drive_train(cfg, 'PWM_STEERING_THROTTLE')
    car = CarBuilder(cfg, CAR_FILE).build()
    controller = web_controller(car)
    calibrate_page_sends(controller, {'config': {'STEERING_LEFT_PWM': 400,
                                                 'THROTTLE_FORWARD_PWM': 450}})
    calibrate_page_sends(controller, {'angle': -1.0, 'throttle': 1.0})
    car.start()
    # the web controller writes the page's angle as steering
    assert car.vehicle.mem['steering'] == -1.0
    assert car.vehicle.mem['throttle'] == 1.0
    dt = cfg.PWM_STEERING_THROTTLE
    steering = fake_pca9685[pin_number(dt['PWM_STEERING_PIN'])].pulses()
    throttle = fake_pca9685[pin_number(dt['PWM_THROTTLE_PIN'])].pulses()
    assert 400 in steering and dt['STEERING_LEFT_PWM'] not in steering
    assert 450 in throttle and dt['THROTTLE_FORWARD_PWM'] not in throttle


def test_i2c_servo_drives_the_pca9685_channels(cfg, fake_pca9685):
    cfg.MAX_LOOPS = 5
    use_drive_train(cfg, 'I2C_SERVO')
    car = CarBuilder(cfg, CAR_FILE).build()
    calibrate_page_sends(web_controller(car), {'angle': 1.0,
                                               'throttle': -1.0})
    car.start()
    assert cfg.STEERING_RIGHT_PWM in \
        fake_pca9685[cfg.STEERING_CHANNEL].pulses()
    assert cfg.THROTTLE_REVERSE_PWM in \
        fake_pca9685[cfg.THROTTLE_CHANNEL].pulses()


def test_throttle_filter_needs_a_second_tap_to_reverse(cfg):
    cfg.MAX_LOOPS = 2
    use_drive_train(cfg, 'MOCK')
    car = CarBuilder(cfg, CAR_FILE).build()
    controller = web_controller(car)
    assert controller.drive_train is None
    assert controller.drive_train_type is None
    controller.throttle = -0.5
    car.start()
    # the first reverse loop passes, the second gives 0 to arm the ESC
    assert car.vehicle.mem['throttle'] == 0.0


def test_calibrate_page_without_drive_train_changes_nothing(cfg):
    """ The old template crashed here: the page set pulses on None. """
    use_drive_train(cfg, 'PWM_STEERING_THROTTLE', gym=True)
    controller = web_controller(CarBuilder(cfg, CAR_FILE).build())
    calibrate_page_sends(controller, {'config': {'STEERING_LEFT_PWM': 400}})
    assert controller.drive_train is None
