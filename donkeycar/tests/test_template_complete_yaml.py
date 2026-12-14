"""
The car of donkeycar/templates/complete.yaml: its loop for the option and
config combinations the complete template supports, and the car built and
driven with a mock camera, a scripted gamepad and a recording drivetrain.

test_drive_wiring.py, test_rc_template_wiring.py and
test_stop_vehicle_wiring.py run their tests on this car as well.
"""
import io
import logging
import os
from contextlib import redirect_stdout
from unittest import mock

import pytest

import donkeycar as dk
from donkeycar.assembly import factory
from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder
from donkeycar.parts.controls.device import ControlChange
from donkeycar.parts.tub_v2 import TubWriter
from donkeycar.parts.web_controller.web import LocalWebController
from donkeycar.tests.drive_harness import (
    COMPLETE_YAML, controller_factory, driving, load_template_config)
from donkeycar.tests.fake_js import FakeInputController

#: JOYSTICK_MAX_THROTTLE of the central config
SCALE = 0.5
#: inputs nothing writes in a car without a pilot, as in complete.py: the
#: pilot writes the transformed image and the pilot steering
NO_PILOT = [('UserPilotCondition', 'cam/image_array_trans'),
            ('DriveMode', 'pilot/angle')]


@pytest.fixture
def car_dir(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    return tmp_path


def central_config(car_dir, **settings):
    """ The central config for a car in car_dir, with the settings. """
    cfg = dk.load_config(os.path.join(car_dir, 'config.py'),
                         car_path=str(car_dir))
    for key, value in settings.items():
        setattr(cfg, key, value)
    return cfg


def plan_of(car_dir, options=None, **settings):
    cfg = central_config(car_dir, **settings)
    return CarBuilder(cfg, COMPLETE_YAML, options or {}).plan()


def unwritten(plan):
    return [(link.reader, link.key)
            for link in CarLoopAnalyzer(plan).unwritten_inputs()]


def part_types(plan):
    """ The class name of each part, or the type name of a creator. """
    names = []
    for part in plan.parts:
        type_name = plan.type_of(part)
        made = factory.part_class(type_name)
        names.append(made.__name__ if made else type_name.rpartition('.')[2])
    return names


@pytest.mark.parametrize('options, settings, expected', [
    ({}, {}, NO_PILOT),
    ({'js': True}, {}, NO_PILOT),
    ({'js': True}, {'CONTROLLER_TYPE': 'pigpio_rc'}, NO_PILOT),
    ({'js': True}, {'CONTROLLER_TYPE': 'MM1'}, NO_PILOT),
    ({'js': True}, {'USE_NETWORKED_JS': True}, NO_PILOT),
    ({}, {'AUTO_RECORD_ON_THROTTLE': False}, NO_PILOT),
    ({'camera': 'stereo'}, {'CAMERA_TYPE': 'WEBCAM'}, NO_PILOT),
    ({}, {'CAMERA_TYPE': 'D435', 'REALSENSE_D435_DEPTH': True}, NO_PILOT),
    ({}, {'DONKEY_GYM': True, 'SIM_RECORD_LOCATION': True}, NO_PILOT),
    ({}, {'DRIVE_TRAIN_TYPE': 'DC_TWO_WHEEL'}, NO_PILOT),
    ({}, {'HAVE_ODOM': True, 'HAVE_IMU': True}, NO_PILOT),
    ({'model': 'pilot.h5'}, {}, []),
    ({'model': 'pilot.h5'}, {'TRAIN_BEHAVIORS': True}, []),
    ({'model': 'pilot.h5'}, {'TRAIN_LOCALIZER': True}, []),
    ({'model': 'pilot.h5', 'type': 'imu'}, {'HAVE_IMU': True}, []),
    ({'model': 'pilot.h5'}, {'USE_LIDAR': True, 'LIDAR_TYPE': 'RP'}, []),
    # the status LED shows the pilot's states, which need a pilot
    ({}, {'HAVE_RGB_LED': True},
     [NO_PILOT[0], ('LedConditionLogic', 'behavior/state'),
      ('LedConditionLogic', 'modelfile/modified'),
      ('LedConditionLogic', 'pilot/loc'), NO_PILOT[1]]),
    # recording during the pilot records the pilot steering
    ({}, {'RECORD_DURING_AI': True},
     NO_PILOT + [('tub_writer', 'pilot/angle')]),
])
def test_inputs_that_no_part_writes(car_dir, options, settings, expected):
    assert unwritten(plan_of(car_dir, options, **settings)) == expected


@pytest.mark.parametrize('camera_type, camera_option, expected', [
    ('MOCK', 'single', ['MockCamera']),
    ('PICAM', 'single', ['PiCamera']),
    ('MIGHTY', 'single', ['MightyCamera']),
    ('D435', 'single', ['RealSense435i']),
    ('WEBCAM', 'stereo', ['Webcam', 'Webcam', 'StereoPair']),
    ('CVCAM', 'stereo', ['CvCam', 'CvCam', 'StereoPair']),
])
def test_the_camera_of_camera_type(car_dir, camera_type, camera_option,
                                   expected):
    plan = plan_of(car_dir, {'camera': camera_option},
                   CAMERA_TYPE=camera_type)
    cameras = [p for p in plan.parts if p.name.startswith('camera')
               or p.name == 'StereoPair']
    assert [part_types(plan)[plan.parts.index(p)] for p in cameras] \
        == expected


def test_the_simulator_replaces_camera_and_drivetrain(car_dir):
    plan = plan_of(car_dir, DONKEY_GYM=True, CAMERA_TYPE='PICAM',
                   DRIVE_TRAIN_TYPE='PWM_STEERING_THROTTLE')
    names = [p.name for p in plan.parts]
    assert names[0] == 'simulator'
    assert not {'camera', 'steering', 'throttle'} & set(names)


def test_differential_drive_splits_the_throttle_before_the_motors(car_dir):
    plan = plan_of(car_dir, DRIVE_TRAIN_TYPE='DC_TWO_WHEEL_L298N')
    names = [p.name for p in plan.parts]
    split = names.index('TwoWheelSteeringThrottle')
    assert names[split + 1:split + 3] == ['left_motor', 'right_motor']
    assert plan.parts[split + 1].inputs == ['left/throttle']


def test_the_tub_records_the_configured_fields(car_dir):
    plan = plan_of(car_dir, HAVE_ODOM=True, HAVE_IMU=True,
                   RECORD_DURING_AI=True)
    tub = next(p for p in plan.parts if p.name == 'tub_writer')
    assert tub.inputs == ['cam/image_array', 'user/angle', 'user/throttle',
                          'user/mode', 'enc/speed', 'imu/accel', 'imu/gyro',
                          'pilot/angle', 'pilot/throttle']


class FakePilot:
    """ A pilot that always steers 0.3 and drives 0.4. """
    def load(self, model_path):
        self.loaded = model_path

    def run(self, image):
        return 0.3, 0.4


def stick(pad, axis, value):
    return lambda: pad.changes.append(ControlChange(None, None, axis, value))


def tub_of(parts):
    return next(p for p in parts if isinstance(p, TubWriter)).tub


@pytest.fixture
def xbox_car(car_dir):
    logging.disable(logging.WARNING)
    yield load_template_config(str(car_dir), COMPLETE_YAML,
                               CONTROLLER_TYPE='xbox')
    logging.disable(logging.NOTSET)


def test_the_stick_drives_and_the_drive_is_recorded(xbox_car):
    """ Throttle forward records, by AUTO_RECORD_ON_THROTTLE. """
    pad = FakeInputController()
    patch = mock.patch(controller_factory(COMPLETE_YAML), return_value=pad)
    steps = [stick(pad, 'right_stick_vert', -1.0),
             stick(pad, 'left_stick_horz', 0.5), lambda: None]
    with driving(COMPLETE_YAML, xbox_car, steps, [patch]) as (
            drivetrain, parts):
        records = list(tub_of(parts))
    assert drivetrain.received == [(0.0, SCALE), (0.5, SCALE), (0.5, SCALE)]
    assert [(r['user/angle'], r['user/throttle'], r['user/mode'])
            for r in records] == [(0.0, SCALE, 'user'), (0.5, SCALE, 'user'),
                                  (0.5, SCALE, 'user')]


def test_the_pilot_drives_in_local_mode(xbox_car, car_dir):
    """ The model option builds the pilot, and DriveMode scales its
    throttle by AI_THROTTLE_MULT. """
    model = car_dir / 'pilot.h5'
    model.write_text('')

    def autopilot(parts):
        web = next(p for p in parts if isinstance(p, LocalWebController))
        web.mode = 'local'

    with mock.patch('donkeycar.utils.get_model_by_type',
                    return_value=FakePilot()):
        assembly = CarBuilder(xbox_car, COMPLETE_YAML,
                              {'model': str(model)}).build()
    vehicle = assembly.vehicle
    parts = [entry['part'] for entry in vehicle.parts]
    autopilot(parts)
    vehicle.update_parts()
    expected = (0.3, 0.4 * xbox_car.AI_THROTTLE_MULT)
    assert (vehicle.mem['steering'], vehicle.mem['throttle']) == expected
    assert vehicle.mem['run_pilot'] is True
    tub_of(parts).close()


def test_the_meta_option_is_tub_metadata(xbox_car):
    xbox_car.METADATA = ['car:test']
    car = CarBuilder(xbox_car, COMPLETE_YAML,
                     {'meta': 'driver:alice,track:home'})
    assembly = car.build()
    tub = tub_of([e['part'] for e in assembly.vehicle.parts])
    assert tub.manifest.metadata == {'driver': 'alice', 'track': 'home',
                                     'car': 'test'}
    tub.close()


def test_a_web_button_click_is_printed(xbox_car):
    def click_w2(parts):
        web = next(p for p in parts if isinstance(p, LocalWebController))
        web.buttons = {'w2': True}

    pad = FakeInputController()
    patch = mock.patch(controller_factory(COMPLETE_YAML), return_value=pad)
    out = io.StringIO()
    with redirect_stdout(out), driving(COMPLETE_YAML, xbox_car, [
            lambda: None], [patch], on_start=click_w2):
        pass
    assert 'web/w2 clicked' in out.getvalue()
    assert 'web/w1 clicked' not in out.getvalue()
