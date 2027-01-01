"""
Parts, class methods and functions that took over what the Python
templates did with lambdas, closures and part objects passed to other
parts, so a car yaml file can wire them through memory.
"""
import os
import sys
from types import SimpleNamespace
from unittest import mock

import pytest

from donkeycar.assembly import factory
from donkeycar.parts.behavior import BehaviorPart
from donkeycar.parts.controls import (
    AxisButton, ShowBehaviorMap, StopVehicle, StopVehicleGesture,
    UserSteering, UserThrottle, is_bound_to_axis)
from donkeycar.parts.controls import mapping as behaviors
from donkeycar.parts.datastore import tub_base_path
from donkeycar.parts.explode import DictValues
from donkeycar.parts.launch import AiLaunch
from donkeycar.parts.pipe import Pipe
from donkeycar.parts.plot import Plotter
from donkeycar.parts.drive_mode import AiRecordingCondition
from donkeycar.parts.transform import (
    Constant, PrintClicked, PrintValues, Vectorizer)
from donkeycar.utils import hide_cuda_devices
from donkeycar.tests.test_led_status import led_status_module

AXIS_MAP = {behaviors.STOP_VEHICLE: '/axis/right_trigger',
            behaviors.STOP_VEHICLE_MODIFIER: '/axis/left_trigger',
            behaviors.INCREASE_MAX_THROTTLE: ['/axis/dpad_vert']}
BUTTON_MAP = {behaviors.STOP_VEHICLE: '/event/button/b/press',
              behaviors.INCREASE_MAX_THROTTLE: '/event/button/up/press'}


def config(behavior_map, controller_type='custom'):
    return SimpleNamespace(
        CONTROLLER_TYPE=controller_type,
        CONTROLLER_BEHAVIOR_MAP=behavior_map, JOYSTICK_DEADZONE=0.01,
        JOYSTICK_STEERING_SCALE=1.0, JOYSTICK_MAX_THROTTLE=0.5,
        JOYSTICK_THROTTLE_DIR=-1.0)


def test_constant_gives_its_value_for_one_or_several_outputs():
    assert Constant(False).run() is False
    assert Constant([0.0, 0.0, 'user']).run('ignored') == [0.0, 0.0, 'user']


def test_print_clicked_prints_the_true_inputs(capsys):
    PrintClicked(['web/w1', 'web/w2', 'web/w3']).run(None, True, False)
    assert capsys.readouterr().out == 'web/w2 clicked\n'


def test_print_values_prints_one_line_with_missing_values_as_zero(capsys):
    PrintValues(['steering', 'throttle', 'wiper']).run(0.5, None, -1)
    assert capsys.readouterr().out == \
        'steering=+0.5000, throttle=+0.0000, wiper=-1.0000\n'


@pytest.mark.parametrize('mode, recording, expected', [
    ('user', False, False), ('user', True, True),
    ('local_angle', False, True), ('local', False, True)])
def test_ai_recording_condition_records_while_the_pilot_drives(
        mode, recording, expected):
    assert AiRecordingCondition().run(mode, recording) is expected


def test_vectorizer_joins_accel_and_gyro():
    assert Vectorizer().run((1, 2, 3), (4, 5, 6)) == [1, 2, 3, 4, 5, 6]


def test_dict_values_gives_fixed_keys():
    part = DictValues(['w1', 'w2', 'w3'])
    assert part.run({'w2': True, 'other': 1}) == (None, True, None)
    assert part.run(None) == (None, None, None)
    assert DictValues(['w1']).run({'w1': False}) is False


def test_behavior_part_increments_after_the_run():
    """ As the template's lambda did, which ran later in the same pass:
    the state of this run is the old one, the next run's the new one. """
    part = BehaviorPart(['left', 'right'])
    assert part.run(increment=12.5)[:2] == (0, 'left')
    assert part.run()[:2] == (1, 'right')
    assert part.run(None)[:2] == (1, 'right')


def test_behavior_part_returns_the_one_hot_array_of_its_state():
    # the increment after the run must not change the array it returned
    part = BehaviorPart(['left', 'right'])
    assert part.run(increment=True) == (0, 'left', [1.0, 0.0])
    assert part.run() == (1, 'right', [0.0, 1.0])


def test_ai_launch_enable_takes_effect_on_the_next_run():
    launch = AiLaunch(launch_duration=10, launch_throttle=0.9)
    assert launch.run('local', 0.2, enable=1.0) == 0.2
    assert launch.run('local', 0.2) == 0.9


def test_tub_base_path(tmp_path):
    assert tub_base_path(str(tmp_path), new_tub=False) == str(tmp_path)
    new = tub_base_path(str(tmp_path), new_tub=True)
    assert os.path.dirname(new) == str(tmp_path)
    assert os.path.basename(new).startswith('tub_')


def test_tub_base_path_expands_the_user_folder(tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    assert tub_base_path('~/data', new_tub=False) == str(tmp_path / 'data')
    new = tub_base_path('~/data', new_tub=True)
    assert os.path.dirname(new) == str(tmp_path / 'data')


def test_hide_cuda_devices():
    with mock.patch.dict(os.environ, {}, clear=False):
        hide_cuda_devices()
        assert os.environ['CUDA_VISIBLE_DEVICES'] == '-1'


def test_stop_vehicle_without_a_vehicle_writes_user_stop():
    assert StopVehicle().run() is True
    assert StopVehicle().run(modifier_state=0) is None


def test_stop_vehicle_with_a_vehicle_stops_it_and_writes_nothing():
    vehicle = SimpleNamespace(on=True)
    assert StopVehicle(vehicle).run() is None
    assert vehicle.on is False


def test_stop_gesture_on_buttons_needs_the_modifier_held():
    gesture = StopVehicleGesture(axes=False)
    assert gesture.run(12.5, None) is True
    assert gesture.run(12.5, 1) is True
    assert gesture.run(12.5, 0) is False
    assert gesture.run(None, 1) is False


def test_stop_gesture_on_axes_is_a_chord_of_both():
    gesture = StopVehicleGesture(axes=True, modifier=True)
    assert gesture.run(-1.0, -1.0) is False
    assert gesture.run(1.0, -1.0) is False
    assert gesture.run(1.0, 1.0) is True
    assert gesture.run(1.0, 1.0) is False   # fires once per squeeze


def test_stop_gesture_on_one_axis_ignores_the_modifier():
    gesture = StopVehicleGesture(axes=True, modifier=False)
    assert gesture.run(1.0, None) is True


def test_is_bound_to_axis():
    assert is_bound_to_axis(AXIS_MAP, behaviors.STOP_VEHICLE)
    assert is_bound_to_axis(AXIS_MAP, behaviors.INCREASE_MAX_THROTTLE)
    assert not is_bound_to_axis(BUTTON_MAP, behaviors.STOP_VEHICLE)
    assert not is_bound_to_axis(BUTTON_MAP, behaviors.EMERGENCY_STOP)


def test_show_behavior_map_names_the_found_controller_first():
    mapper = mock.Mock()
    web_buttons = object()
    ShowBehaviorMap(mapper, others=[web_buttons])('pad')
    mapper.show_map.assert_called_once_with('pad', web_buttons)


@pytest.mark.parametrize('behavior_map, made', [
    (AXIS_MAP, AxisButton), (BUTTON_MAP, Pipe), ({}, Pipe)])
def test_behavior_press_follows_the_map(behavior_map, made):
    part = factory.make('controls.behaviors.behavior_press', {
        'cfg': config(behavior_map),
        'behavior': behaviors.INCREASE_MAX_THROTTLE, 'direction': -1})
    assert type(part) is made


def test_behavior_press_on_a_dpad_axis_fires_once_per_push():
    part = factory.make('controls.behaviors.behavior_press', {
        'cfg': config(AXIS_MAP),
        'behavior': behaviors.INCREASE_MAX_THROTTLE, 'direction': -1})
    assert [part.run(v) for v in (-1.0, -1.0, 0.0, -1.0)] \
        == [True, False, False, True]


def test_stop_vehicle_gesture_from_config_follows_the_map():
    on_axes = StopVehicleGesture.from_config(config(AXIS_MAP))
    on_buttons = StopVehicleGesture.from_config(config(BUTTON_MAP))
    assert on_axes.chord is not None and on_axes.modifier
    assert on_buttons.chord is None and not on_buttons.modifier


@pytest.mark.parametrize('controller_type, steering, throttle', [
    ('xbox', 0.5, -0.5 * 0.5),   # a gamepad: scaled and turned round
    ('MM1', 0.5, 0.5),           # an RC receiver: as it reads
])
def test_user_steering_and_throttle_from_config(
        controller_type, steering, throttle):
    cfg = config({}, controller_type)
    user_steering = UserSteering.from_config(cfg)
    user_throttle = UserThrottle.from_config(cfg)
    assert isinstance(user_steering, UserSteering)
    assert isinstance(user_throttle, UserThrottle)
    assert user_steering.run(0.5) == steering
    assert user_throttle.run(0.5) == throttle


@pytest.mark.parametrize('type_name, expected', [
    ('controls.behaviors.UserSteering.from_config', UserSteering),
    ('controls.behaviors.UserThrottle.from_config', UserThrottle),
    ('controls.behaviors.StopVehicleGesture.from_config',
     StopVehicleGesture),
    ('plot.Plotter.from_names', Plotter),
    # a function: the class of its part depends on the map
    ('controls.behaviors.behavior_press', None),
])
def test_part_class_of_the_class_methods_and_functions(type_name, expected):
    assert factory.part_class(type_name) is expected


@pytest.mark.parametrize('direction, pushes, fired', [
    (None, (1.0, 1.0, 0.0, -1.0), [True, False, False, False]),
    (1, (1.0, -1.0), [True, False]),
    (-1, (1.0, -1.0), [False, True]),
])
def test_behavior_press_direction_defaults_to_positive(
        direction, pushes, fired):
    arguments = {'cfg': config(AXIS_MAP),
                 'behavior': behaviors.INCREASE_MAX_THROTTLE}
    if direction is not None:
        arguments['direction'] = direction
    part = factory.make('controls.behaviors.behavior_press', arguments)
    assert [part.run(v) for v in pushes] == fired


@pytest.mark.parametrize('names, output', [
    (['a', 'b'], 'a = +1.000, b = +2.000\n'),
    (['a'], 'a = +1.000\n'),
])
def test_plotter_from_names_makes_a_plotter_of_those_names(
        capsys, names, output):
    plotter = Plotter.from_names(names)
    assert plotter.names == tuple(names)
    plotter.run(1, 2)
    assert capsys.readouterr().out == output


def test_tub_telemetry_publishes_numbers_and_texts_of_the_record():
    from donkeycar.parts.telemetry import TubTelemetry
    cfg = SimpleNamespace(
        TELEMETRY_PUBLISH_PERIOD=1, TELEMETRY_DEFAULT_INPUTS='pilot/angle',
        TELEMETRY_DEFAULT_TYPES='float', TELEMETRY_DONKEY_NAME='car',
        TELEMETRY_MQTT_BROKER_HOST='localhost', TELEMETRY_MQTT_TOPIC_TEMPLATE=
        'donkey/%s', TELEMETRY_MQTT_JSON_ENABLE=False,
        TELEMETRY_MQTT_BROKER_PORT=1883, TELEMETRY_LOGGING_ENABLE=False)
    with mock.patch('donkeycar.parts.telemetry.MQTTClient'):
        fields = {'cam/image_array': 'image_array', 'user/angle': 'float',
                  'user/mode': 'str'}
        # the inputs as the car yaml file gives them: keys and the fields
        telemetry = TubTelemetry(cfg, [['pilot/angle'], fields], fields)
    reported = []
    telemetry.report = reported.append
    telemetry.run_threaded(0.1, 'image', 0.2, 'user')
    assert reported == [{'pilot/angle': 0.1, 'user/angle': 0.2,
                         'user/mode': 'user'}]


def test_rgb_led_shows_the_color_it_is_given():
    with led_status_module() as led_status:
        led = led_status.RGB_LED(1, 2, 3)
        led.run(-1, (5, 6, 7))
        assert led.rgb == (5, 6, 7)
        assert led.on is True
        led.run(0, None)
        assert led.rgb == (5, 6, 7) and led.on is False


def test_rgb_led_stays_dark_in_the_off_half_of_a_blink():
    # the status LED gets its color every loop, also while it blinks
    with led_status_module() as led_status:
        led = led_status.RGB_LED(1, 2, 3)
        # the mock GPIO.PWM gives all three pins one object, so the last
        # duty is the blue one
        duty = led.pwm_b.ChangeDutyCycle
        with mock.patch.object(led_status.time, 'time', return_value=100):
            led.run(0.5, (5, 6, 7))
        assert led.on is True and duty.call_args == mock.call(7)
        with mock.patch.object(led_status.time, 'time', return_value=100.6):
            led.run(0.5, (5, 6, 7))
        assert led.on is False and duty.call_args == mock.call(0)
        with mock.patch.object(led_status.time, 'time', return_value=100.7):
            led.run(0.5, (8, 9, 10))
        assert led.on is False and duty.call_args == mock.call(0)
        assert led.rgb == (8, 9, 10)
        with mock.patch.object(led_status.time, 'time', return_value=101.2):
            led.run(0.5, (8, 9, 10))
        assert led.on is True and duty.call_args == mock.call(10)


def test_tub_telemetry_refuses_to_publish_a_key_it_does_not_read():
    from donkeycar.parts.telemetry import TubTelemetry
    cfg = mock.MagicMock(TELEMETRY_DEFAULT_INPUTS='pilot/angle',
                         TELEMETRY_DEFAULT_TYPES='float',
                         TELEMETRY_LOGGING_ENABLE=False)
    with mock.patch('donkeycar.parts.telemetry.MQTTClient'), \
            pytest.raises(ValueError, match='pilot/angle'):
        TubTelemetry(cfg, ['user/angle'], {'user/angle': 'float'})


# Hardware modules the IMU parts import, replaced by mocks.
IMU_HARDWARE_MODULES = ['board', 'busio', 'adafruit_mpu6050',
                        'adafruit_bno055', 'mpu6050', 'adafruit_bno08x',
                        'adafruit_bno08x.i2c']


@pytest.fixture
def imu_module():
    modules = {name: mock.MagicMock() for name in IMU_HARDWARE_MODULES}
    with mock.patch.dict('sys.modules', modules):
        import importlib
        import donkeycar.parts.imu as imu
        yield importlib.reload(imu), modules


def test_an_imu_without_address_uses_the_sensors_default(imu_module):
    imu, modules = imu_module
    imu.IMU(addr=None, sensor=imu.SENSOR_MPU6050)
    modules['mpu6050'].mpu6050.assert_called_once_with(0x68)
    imu.Bno08xIMU(addr=None)
    bno = modules['adafruit_bno08x.i2c'].BNO08X_I2C
    assert bno.call_args.kwargs['address'] == 0x4A
