"""
The car of donkeycar/templates/cv_control.yaml: its loop for the option
and config combinations the cv_control template supports, the car built
and driven with a mock camera that shows a yellow line, a scripted gamepad
and a recording drivetrain, and the colour camera check, with the Mighty
SDK mocked as in test_mighty_templates.py.
"""
import logging
import os
from unittest import mock

import numpy as np
import pytest

from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.camera import MockCamera
from donkeycar.parts.controls import AdjustPid
from donkeycar.parts.controls.device import ControlChange
from donkeycar.parts.controls.factory import DEFAULT_BEHAVIOR_MAPS
from donkeycar.parts.controls import mapping as behaviors
from donkeycar.parts.line_follower import LineFollower
from donkeycar.parts.mighty import MightyCamera
from donkeycar.parts.tub_v2 import TubWriter
from donkeycar.tests.drive_harness import (
    RecordingDrivetrain, build_yaml, close_tubs, load_template_config,
    parts_of, plan_yaml, run_passes, set_web_mode, unwritten)
from donkeycar.tests.fake_js import FakeInputController
from donkeycar.tests.test_mighty_templates import GreyController

CV_CONTROL_YAML = os.path.join(TEMPLATES_PATH, 'cv_control.yaml')
#: the yaml type of the simulator
GYM_TYPE = 'dgym.DonkeyGymEnv.at_host'
#: JOYSTICK_MAX_THROTTLE of the central config
SCALE = 0.5
#: where the yellow line is in the image, and where the pilot wants it
LINE_PIXEL, TARGET_PIXEL = 100, 80


def plan_of(car_dir, options=None, **settings):
    return plan_yaml(CV_CONTROL_YAML, car_dir, options, **settings)


@pytest.mark.parametrize('options, settings', [
    ({}, {}),
    ({'js': True}, {}),
    ({'js': True}, {'CONTROLLER_TYPE': 'pigpio_rc'}),
    ({}, {'AUTO_RECORD_ON_THROTTLE': False}),
    ({}, {'OVERLAY_IMAGE': False}),
    ({}, {'USE_SSD1306_128_32': True}),
    ({}, {'DONKEY_GYM': True}),
    ({'camera': 'stereo'}, {'CAMERA_TYPE': 'WEBCAM'}),
    ({}, {'DRIVE_TRAIN_TYPE': 'DC_TWO_WHEEL'}),
])
def test_no_input_is_left_unwritten(car_dir, options, settings):
    assert unwritten(plan_of(car_dir, options, **settings)) == []


def test_the_controller_keys_come_from_the_config(car_dir):
    plan = plan_of(car_dir, CV_CONTROLLER_INPUTS=['cam/image_array'],
                   CV_CONTROLLER_OUTPUTS=['pilot/steering', 'pilot/throttle',
                                          'cv/image_array'],
                   CV_CONTROLLER_CONDITION='run_user')
    [part] = [p for p in plan.parts if p.name == 'pilot']
    assert (part.inputs, part.outputs, part.run_condition) == (
        ['cam/image_array'], ['pilot/steering', 'pilot/throttle',
                              'cv/image_array'], 'run_user')


PILOT_TYPES = [
    ({}, 'line_follower.LineFollower'),
    ({'CV_CONTROLLER_MODULE': 'donkeycar.parts.line_follower',
      'CV_CONTROLLER_CLASS': 'LineFollower'}, 'line_follower.LineFollower'),
    ({'CV_CONTROLLER_MODULE': 'donkeycar.parts.line_follower'},
     'line_follower.LineFollower'),
    ({'CV_CONTROLLER_MODULE': 'donkeycar.tests.test_mighty_templates',
      'CV_CONTROLLER_CLASS': 'GreyController'},
     'line_follower.cv_controller'),
    ({'CV_CONTROLLER_CLASS': 'Other'}, 'line_follower.cv_controller'),
]


@pytest.mark.parametrize('settings, pilot_type', PILOT_TYPES)
def test_exactly_one_pilot_is_planned(car_dir, settings, pilot_type):
    plan = plan_of(car_dir, **settings)
    pilots = [p.entry['type'] for p in plan.parts if p.name == 'pilot']
    assert pilots == [pilot_type]


def test_the_pid_tuning_steps_are_the_cv_settings(car_dir):
    plan = plan_of(car_dir, CV_PID_P_DELTA=0.0)
    names = [p.name for p in plan.parts]
    assert 'increase_pid_p' not in names
    assert 'increase_pid_d' in names


def line_image(cfg):
    """ A black camera image with a yellow line at LINE_PIXEL. """
    image = np.zeros((cfg.IMAGE_H, cfg.IMAGE_W, 3), dtype=np.uint8)
    image[:, LINE_PIXEL] = (255, 255, 0)
    return image


@pytest.fixture
def car(car_dir):
    behavior_map = dict(DEFAULT_BEHAVIOR_MAPS['xbox'])
    behavior_map[behaviors.INCREASE_PID_D] = '/event/button/more_d/press'
    logging.disable(logging.WARNING)
    yield load_template_config(
        str(car_dir), CONTROLLER_TYPE='xbox',
        CONTROLLER_BEHAVIOR_MAP=behavior_map, WEB_CONTROL_PORT=0,
        TARGET_PIXEL=TARGET_PIXEL, THROTTLE_INITIAL=0.25,
        CV_PID_I=0.0, CV_PID_D=0.0)
    logging.disable(logging.NOTSET)


def build(cfg, pad):
    drivetrain = RecordingDrivetrain()
    vehicle = build_yaml(CV_CONTROL_YAML, cfg, drivetrain, pad)
    next(e['part'] for e in vehicle.parts
         if isinstance(e['part'], MockCamera)).frame = line_image(cfg)
    return vehicle, drivetrain


def test_the_line_follower_drives_with_the_cv_settings(car):
    """ Steering CV_PID_P times the line's offset from TARGET_PIXEL; off
    the target, the throttle drops by CV_THROTTLE_STEP to THROTTLE_MIN. """
    vehicle, drivetrain = build(car, FakeInputController())
    first_image = []
    run_passes(vehicle, [lambda: None, lambda: first_image.append(
        vehicle.mem['cv/image_array'])], on_start=set_web_mode)
    close_tubs(parts_of(vehicle))
    steering = pytest.approx(car.CV_PID_P * (TARGET_PIXEL - LINE_PIXEL))
    throttles = [0.25 - car.CV_THROTTLE_STEP, car.THROTTLE_MIN]
    assert drivetrain.received == [
        (steering, pytest.approx(t * car.AI_THROTTLE_MULT))
        for t in throttles]
    assert vehicle.mem['run_pilot'] is True
    # OVERLAY_IMAGE: the web page shows the controller's image, drawn over
    # the camera image; the controller runs later, so one pass behind
    shown = vehicle.mem['ui/image_array']
    assert shown is first_image[0]
    assert not np.array_equal(shown, vehicle.mem['cam/image_array'])


def test_the_user_drive_is_recorded(car):
    pad = FakeInputController()
    vehicle, drivetrain = build(car, pad)
    forward = ControlChange(axis='right_stick_vert', axis_value=-1.0)
    left = ControlChange(axis='left_stick_horz', axis_value=-0.5)
    parts = run_passes(vehicle, [lambda: pad.changes.append(forward),
                                 lambda: pad.changes.append(left)])
    tub = next(p for p in parts if isinstance(p, TubWriter)).tub
    records = [(r['steering'], r['throttle']) for r in tub]
    close_tubs(parts_of(vehicle))
    assert drivetrain.received == [(0.0, SCALE), (-0.5, SCALE)]
    assert records == drivetrain.received


def test_the_tuning_button_trims_the_controllers_pid(car):
    pad = FakeInputController()
    vehicle, _ = build(car, pad)
    parts = run_passes(vehicle, [lambda: pad.changes.extend([
        ControlChange(button='more_d', button_state=1),
        ControlChange(button='more_d', button_state=0)])])
    close_tubs(parts_of(vehicle))
    pid = next(p for p in parts if isinstance(p, LineFollower)).pid
    assert all(p.pid is pid for p in parts if isinstance(p, AdjustPid))
    assert pid.Kd == pytest.approx(car.CV_PID_D_DELTA)


@pytest.fixture
def sdk(mighty_sdk):
    """ Clients that deliver frames, for the Mighty camera. """
    mighty_sdk.frames = True
    return mighty_sdk


@pytest.fixture
def mighty_car(car_dir):
    logging.disable(logging.WARNING)
    yield load_template_config(
        str(car_dir), CAMERA_TYPE='MIGHTY', IMAGE_W=320,
        IMAGE_H=200, IMAGE_DEPTH=1, CAMERA_FRAMERATE=12, WEB_CONTROL_PORT=0,
        USE_JOYSTICK_AS_DEFAULT=False)
    logging.disable(logging.NOTSET)


def test_the_mighty_is_refused_before_connecting(mighty_car, sdk):
    with mock.patch('donkeycar.assembly.builder.Vehicle') as vehicle, \
            pytest.raises(ValueError) as caught:
        CarBuilder(mighty_car, CV_CONTROL_YAML).build()
    assert str(caught.value) == (
        f"{CV_CONTROL_YAML}: part pilot: "
        'cv_control cannot start: its autopilot, donkeycar.parts.'
        'line_follower.LineFollower, finds the line by colour '
        '(COLOR_THRESHOLD_LOW/HIGH), but CAMERA_TYPE = "MIGHTY" is a '
        'monochrome camera. In myconfig.py choose a colour camera (e.g. '
        'PICAM, WEBCAM or CVCAM) with IMAGE_DEPTH = 3, or set '
        'CV_CONTROLLER_MODULE and CV_CONTROLLER_CLASS to a controller that '
        'works on greyscale images.')
    sdk.MightyClient.assert_not_called()
    assert not vehicle.return_value.add.called


def test_depth_one_is_refused_for_any_camera(mighty_car):
    mighty_car.CAMERA_TYPE = 'MOCK'
    with pytest.raises(ValueError, match='IMAGE_DEPTH = 1 gives greyscale '
                                         'images. In myconfig.py set '
                                         'IMAGE_DEPTH = 3,'):
        CarBuilder(mighty_car, CV_CONTROL_YAML).build()


def test_the_simulator_skips_the_colour_check(mighty_car, sdk):
    """ The simulator gives colour images, whatever CAMERA_TYPE and
    IMAGE_DEPTH say; the car gets past the check to the simulator. """
    mighty_car.DONKEY_GYM = True
    error = RuntimeError('past the colour check')
    with mock.patch('donkeycar.assembly.factory.resolve_type',
                    side_effect=wrap_simulator(error)):
        with pytest.raises(RuntimeError, match='past the colour check'):
            CarBuilder(mighty_car, CV_CONTROL_YAML).build()
    sdk.MightyClient.assert_not_called()


def wrap_simulator(error):
    """ resolve_type, with the simulator raising error when made. """
    from donkeycar.assembly.factory import resolve_type as real

    def resolve(type_name):
        if type_name == GYM_TYPE:
            raise error
        return real(type_name)
    return resolve


def test_a_custom_controller_runs_with_the_mighty_camera(mighty_car, sdk):
    mighty_car.CV_CONTROLLER_MODULE = 'donkeycar.tests.test_mighty_templates'
    mighty_car.CV_CONTROLLER_CLASS = 'GreyController'
    vehicle = build_yaml(CV_CONTROL_YAML, mighty_car, RecordingDrivetrain())
    parts = parts_of(vehicle)
    camera = next(p for p in parts if isinstance(p, MightyCamera))
    controller = next(p for p in parts if isinstance(p, GreyController))
    try:
        assert camera.size == (320, 200)
        vehicle.mem['user/mode'] = 'local'
        run_passes(vehicle, [lambda: None])
        assert controller.calls == 1
    finally:
        camera.shutdown()
        close_tubs(parts_of(vehicle))
    [client] = sdk.clients
    client.connect.assert_called_once()
    client.disconnect.assert_called_once()
