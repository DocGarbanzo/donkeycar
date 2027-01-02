"""
The car of donkeycar/templates/complete.yaml: its loop for the option and
config combinations the complete template supports, and the car built and
driven with a mock camera, a scripted gamepad and a recording drivetrain.

test_drive_wiring.py, test_rc_template_wiring.py and
test_stop_vehicle_wiring.py run their tests on this car as well.
"""
import io
import logging
import sys
from contextlib import redirect_stdout
from unittest import mock

import numpy as np
import pytest

from donkeycar.assembly import factory
from donkeycar.assembly.builder import CarBuilder
from donkeycar.parts.controls.device import ControlChange
from donkeycar.parts.image import STEREO_CAMERA_TYPES
from donkeycar.parts.tub_v2 import TubWriter
from donkeycar.parts.web_controller.web import LocalWebController
from donkeycar.tests.drive_harness import (
    COMPLETE_YAML, CONTROLLER_FACTORY, central_config, driving,
    load_template_config, plan_yaml, set_web_mode, unwritten)
from donkeycar.tests.fake_js import FakeInputController
from donkeycar.tests.yaml_car_fakes import fake_types

#: JOYSTICK_MAX_THROTTLE of the central config
SCALE = 0.5
#: inputs nothing writes in a car without a pilot, as in complete.py: the
#: pilot writes the transformed image and the pilot steering
NO_PILOT = [('UserPilotCondition', 'cam/image_array_trans'),
            ('DriveMode', 'pilot/angle')]


def plan_of(car_dir, options=None, **settings):
    return plan_yaml(COMPLETE_YAML, car_dir, options, **settings)


def part_types(plan):
    """ The class name of each part, or its type when the type is not a
    class. """
    names = []
    for part in plan.parts:
        type_name = part.entry['type']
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


def test_a_stereo_camera_needs_two_webcams_or_cvcams(car_dir):
    # with the central CAMERA_TYPE PICAM no camera would write the images
    # of the pair, and the car would drive without an image
    with pytest.raises(ValueError, match='StereoPair.*WEBCAM or CVCAM'):
        plan_of(car_dir, {'camera': 'stereo'}, CAMERA_TYPE='PICAM')


class FakeBgrWebcam:
    """ A webcam that sees one colour: blue for camera 0, red for camera
    1, in BGR order as an OpenCV camera gives it. """
    def __init__(self, image_w, image_h, image_d, camera_index):
        bgr = (255, 0, 0) if camera_index == 0 else (0, 0, 255)
        self.image = np.full((image_h, image_w, image_d), bgr, np.uint8)

    def update(self):
        pass

    def run_threaded(self):
        return self.image


@pytest.mark.parametrize('camera_type', STEREO_CAMERA_TYPES)
def test_each_stereo_camera_type_writes_both_images(car_dir, camera_type):
    plan = plan_of(car_dir, {'camera': 'stereo'}, CAMERA_TYPE=camera_type)
    outputs = [p.outputs for p in plan.parts
               if p.name in ('camera_a', 'camera_b')]
    assert outputs == [['cam/image_array_a'], ['cam/image_array_b']]


def test_the_stereo_pair_is_made_of_the_rgb_images(car_dir, monkeypatch):
    cfg = load_template_config(str(car_dir), CAMERA_TYPE='WEBCAM',
                               BGR2RGB=True, CONTROLLER_TYPE='xbox')
    fake_types(monkeypatch, {'camera.Webcam': FakeBgrWebcam})
    pad = FakeInputController()
    with mock.patch(CONTROLLER_FACTORY, return_value=pad):
        assembly = CarBuilder(cfg, COMPLETE_YAML, {'camera': 'stereo'}).build()
    assembly.vehicle.update_parts()
    tub_of([e['part'] for e in assembly.vehicle.parts]).close()
    pair = assembly.vehicle.mem['cam/image_array']
    # red in channel 0 and green in channel 1 are the grey values of the
    # blue and the red image, by the weights 0.114 and 0.299 of rgb2gray
    assert (pair[0, 0, 0], pair[0, 0, 1]) == (29, 76)


def made_camera(car_dir, module, hardware, **settings):
    """ The camera part of complete.yaml, made with a mock of the hardware
    module its part module imports, and the camera's plan. """
    cfg = central_config(car_dir, **settings)
    builder = CarBuilder(cfg, COMPLETE_YAML, {})
    camera = next(p for p in builder.plan().parts if p.name == 'camera')
    device = mock.MagicMock()
    # one connected device, for the OAK-D's device lookup
    device.Device.getAllAvailableDevices.return_value = [mock.MagicMock()]
    with mock.patch.dict(sys.modules, {hardware: device}):
        sys.modules.pop(f'donkeycar.parts.{module}', None)
        arguments = builder.resolve(camera.entry['arguments'])
        part = factory.make(camera.entry['type'], arguments)
    return cfg, camera, part


def test_the_d435_writes_image_depth_and_two_imu_vectors(car_dir):
    cfg, camera, part = made_camera(car_dir, 'realsense435i', 'pyrealsense2',
                                    CAMERA_TYPE='D435',
                                    REALSENSE_D435_IMU=True)
    part.color_image, part.depth_image = 'image', 'depth'
    part.acceleration_x, part.acceleration_y, part.acceleration_z = 1, 2, 3
    part.gyroscope_x, part.gyroscope_y, part.gyroscope_z = 4, 5, 6
    values = part.run_threaded()
    assert len(values) == len(camera.outputs)
    assert dict(zip(camera.outputs, values)) == {
        'cam/image_array': 'image', 'cam/depth_array': 'depth',
        'imu/accel': (1, 2, 3), 'imu/gyro': (4, 5, 6)}
    # the pilot gets images of the size it was trained with
    assert (part.width, part.height, part.channels) \
        == (cfg.IMAGE_W, cfg.IMAGE_H, cfg.IMAGE_DEPTH)
    assert part.resize


def test_the_oakd_makes_images_of_the_configured_size(car_dir):
    cfg, camera, part = made_camera(car_dir, 'oak_d', 'depthai',
                                    CAMERA_TYPE='OAKD')
    assert (part.width, part.height) == (cfg.IMAGE_W, cfg.IMAGE_H)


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


@pytest.mark.parametrize('settings, key, expected', [
    # the lidar of the car, of the simulator, of both
    ({'USE_LIDAR': True, 'LIDAR_TYPE': 'RP'}, 'lidar/dist_array', 'nparray'),
    ({'DONKEY_GYM': True, 'SIM_RECORD_LIDAR': True}, 'lidar/dist_array',
     'nparray'),
    ({'USE_LIDAR': True, 'LIDAR_TYPE': 'RP', 'DONKEY_GYM': True,
      'SIM_RECORD_LIDAR': True}, 'lidar/dist_array', 'nparray'),
    ({}, 'lidar/dist_array', None),
    # the depth of a D435 or an OAK-D
    ({'CAMERA_TYPE': 'D435', 'REALSENSE_D435_DEPTH': True},
     'cam/depth_array', 'gray16_array'),
    ({'CAMERA_TYPE': 'OAKD', 'OAKD_DEPTH': True}, 'cam/depth_array',
     'gray16_array'),
    ({'CAMERA_TYPE': 'D435', 'REALSENSE_D435_DEPTH': False},
     'cam/depth_array', None),
])
def test_the_tub_field_of_lidar_and_depth(car_dir, settings, key, expected):
    # one field for either of two conditions; as two lists, both added
    # the key
    builder = CarBuilder(central_config(car_dir, **settings), COMPLETE_YAML,
                         {})
    tub = next(p for p in builder.plan().parts if p.name == 'tub_writer')
    fields = builder.resolve(tub.entry['arguments']['fields'])
    assert fields.get(key) == expected
    # the loop inputs are the keys of the fields, in order
    assert list(fields) == tub.inputs


#: the tub fields (key, type) each group of settings adds, in tub order
IMU_FIELDS = {'imu/accel': 'vector', 'imu/gyro': 'vector'}
LOCATION_FIELDS = {'pos/pos': 'vector', 'pos/speed': 'float',
                   'pos/cte': 'float'}
GYROACCEL_FIELDS = {'gyro/gyro': 'vector', 'accel/accel': 'vector'}
VELOCITY_FIELDS = {'vel/vel': 'vector'}
BEHAVIOR_FIELDS = {'behavior/state': 'int', 'behavior/label': 'str',
                   'behavior/one_hot_state_array': 'vector'}
PERFMON_FIELDS = {'perf/cpu': 'float', 'perf/mem': 'float',
                  'perf/freq': 'float'}
#: the fields every tub has
BASE_FIELDS = {'cam/image_array': 'image_array', 'user/angle': 'float',
               'user/throttle': 'float', 'user/mode': 'str'}
GYM = {'DONKEY_GYM': True}
#: the simulator records no location, gyro/accel or velocity, so a case
#: sets only what it tests
NO_SIM = {'SIM_RECORD_LOCATION': False, 'SIM_RECORD_GYROACCEL': False,
          'SIM_RECORD_VELOCITY': False}
#: a D435 without its depth image, so only the IMU differs
NO_DEPTH = {'CAMERA_TYPE': 'D435', 'REALSENSE_D435_DEPTH': False}


@pytest.mark.parametrize('settings, extra', [
    ({}, {}),
    ({'HAVE_IMU': True}, IMU_FIELDS),
    ({**NO_DEPTH, 'REALSENSE_D435_IMU': True}, IMU_FIELDS),
    ({**NO_DEPTH, 'REALSENSE_D435_IMU': False}, {}),
    ({'HAVE_IMU': False, 'REALSENSE_D435_IMU': True}, {}),
    ({**GYM, **NO_SIM, 'SIM_RECORD_LOCATION': True}, LOCATION_FIELDS),
    ({**GYM, **NO_SIM, 'SIM_RECORD_GYROACCEL': True}, GYROACCEL_FIELDS),
    ({**GYM, **NO_SIM, 'SIM_RECORD_VELOCITY': True}, VELOCITY_FIELDS),
    ({**GYM, **NO_SIM}, {}),
    ({'SIM_RECORD_LOCATION': True, 'SIM_RECORD_GYROACCEL': True,
      'SIM_RECORD_VELOCITY': True}, {}),
    ({'TRAIN_BEHAVIORS': True, 'BEHAVIOR_LIST': ['a', 'b']},
     BEHAVIOR_FIELDS),
    ({'HAVE_PERFMON': True}, PERFMON_FIELDS),
])
def test_the_tub_fields_of_imu_simulator_and_other_settings(
        car_dir, settings, extra):
    # the simulator records only when it is the car; the fields of one
    # setting come together and in the order of the template
    builder = CarBuilder(central_config(car_dir, **settings), COMPLETE_YAML,
                         {})
    tub = next(p for p in builder.plan().parts if p.name == 'tub_writer')
    fields = builder.resolve(tub.entry['arguments']['fields'])
    assert fields == {**BASE_FIELDS, **extra}
    assert list(fields) == tub.inputs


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
    yield load_template_config(str(car_dir), CONTROLLER_TYPE='xbox')
    logging.disable(logging.NOTSET)


def test_the_stick_drives_and_the_drive_is_recorded(xbox_car):
    """ Throttle forward records, by AUTO_RECORD_ON_THROTTLE. """
    pad = FakeInputController()
    patch = mock.patch(CONTROLLER_FACTORY, return_value=pad)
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

    with mock.patch('donkeycar.utils.get_model_by_type',
                    return_value=FakePilot()):
        assembly = CarBuilder(xbox_car, COMPLETE_YAML,
                              {'model': str(model)}).build()
    vehicle = assembly.vehicle
    parts = [entry['part'] for entry in vehicle.parts]
    set_web_mode(parts, 'local')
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
    patch = mock.patch(CONTROLLER_FACTORY, return_value=pad)
    out = io.StringIO()
    with redirect_stdout(out), driving(COMPLETE_YAML, xbox_car, [
            lambda: None], [patch], on_start=click_w2):
        pass
    assert 'web/w2 clicked' in out.getvalue()
    assert 'web/w1 clicked' not in out.getvalue()
