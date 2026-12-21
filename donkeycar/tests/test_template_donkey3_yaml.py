"""
Tests of the donkey3 car yaml files: the inputs no part writes for the
option combinations of each command, and the car built with fake hardware
driving its loop, from the RC signals to the pwm pulses and the tub.
"""
import importlib
import logging
import os
import sys
from unittest import mock

import pytest

from donkeycar.assembly import creators, factory
from donkeycar.assembly.builder import load_car_file
from donkeycar.assembly.drive import parse_options
from donkeycar.tests.yaml_car_fakes import (  # noqa: F401 keep_log_level
    ACCEL, HZ, IMAGE_VALUE, PILOT_ANGLE, PILOT_THROTTLE, RC_CENTER, RC_MAX,
    RC_MIN, SPEED, FakeOutput, FakePart, FakePilot, RcSignals, add_model,
    build, car_config, fake_hardware, keep_log_level, part, plan, run_loops,
    shut_down, template, unwritten)


#: the port and host the simulator listens at by default, as literals so
#: the tests check the documented defaults of dgym
SIM_PORT = 9091
SIM_HOST = '127.0.0.1'
#: the yaml type of the simulator
GYM_TYPE = 'dgym.DonkeyGymEnv.at_host'
#: a port of a simulator that is not the default
PORT = 9999


class FakeGym(FakePart):
    """ The simulator: keeps the steering and throttle it was sent. """
    def run(self, angle, throttle):
        self.received.append((angle, throttle))
        done = len(self.received) == 2
        return (None, [0.0, 0.0, 0.1 * len(self.received)], SPEED, 0.0,
                0.0, 0, done)


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    return car_config(tmp_path, DRIVE_LOOP_HZ=HZ)


@pytest.fixture
def signals(cfg, monkeypatch):
    # the wiper channel is off at its lowest duty cycle, not at the center
    rc = RcSignals({cfg.DATA_WIPER_RC_GPIO: RC_MIN})
    fake_hardware(monkeypatch, rc, {GYM_TYPE: FakeGym})
    monkeypatch.setitem(factory.CREATORS, 'pilot', FakePilot)
    return rc


@pytest.fixture(autouse=True)
def gym_modules(monkeypatch):
    """ The simulator modules, which the gym parts import, as mocks. """
    for name in ('gymnasium', 'gym_donkeycar'):
        monkeypatch.setitem(sys.modules, name, mock.MagicMock())


# --- inputs that no part writes ------------------------------------------

def test_rc_driving_leaves_the_pilot_keys_unwritten(cfg, signals):
    assert unwritten(plan(cfg, 'donkey3.yaml')) == [
        ('EStop', 'user/mode'), ('tub_writer', 'pilot/angle'),
        ('tub_writer', 'pilot/throttle'), ('tub_writer', 'user/mode'),
        ('LEDStatus', 'user/mode')]


def test_recording_with_a_pilot_reads_keys_nobody_writes(cfg, signals):
    cfg.RECORD_DURING_AI = True
    model = add_model(cfg)
    assert unwritten(plan(cfg, 'donkey3.yaml', model=model)) == [
        ('RecordingCondition', 'dummy'),
        ('RecordingCondition', 'pilot_or_user/speed')]


def test_lap_pilot_reads_the_web_controller_sliders(cfg, signals):
    model = add_model(cfg, model_type='sq_mem_lap')
    assert unwritten(plan(cfg, 'donkey3.yaml', model=model)) == [
        ('LocalWebController', 'tub/num_records'),
        ('LEDStatus', 'user/wiper_triggered')]


def test_gym_imu_lap_pilot_reads_imu_keys_the_sim_does_not_write(cfg,
                                                                 signals):
    model = add_model(cfg, model_type='sq_mem_lap', name='pilot_imu_1')
    assert unwritten(plan(cfg, 'donkey3_gym.yaml', model=model)) == [
        ('LocalWebController', 'tub/num_records'),
        ('ImuCombinerNormaliser', 'car/accel'),
        ('ImuCombinerNormaliser', 'car/gyro')]


def test_gym_recording_reads_a_state_nobody_writes(cfg, signals):
    assert unwritten(plan(cfg, 'donkey3_gym.yaml')) == [
        ('DriveMode', 'pilot/angle'), ('DriveMode', 'pilot/throttle'),
        ('tub_writer', 'user/state')]


def test_bench_has_no_tub_for_the_web_controller(cfg, signals):
    model = add_model(cfg, model_type='sq_mem_lap')
    assert unwritten(plan(cfg, 'donkey3_bench.yaml', model=model)) == [
        ('LocalWebController', 'tub/num_records')]


def test_other_commands_write_all_their_inputs(cfg, signals):
    for car_file in ('donkey3_calibrate.yaml', 'donkey3_stream.yaml',
                     'donkey3_led.yaml'):
        assert unwritten(plan(cfg, car_file)) == [], car_file


# --- driving the built car ------------------------------------------------

def test_rc_driving_records_while_throttle_is_forward(cfg, signals):
    signals.update({cfg.STEERING_RC_GPIO: RC_MAX,
                    cfg.THROTTLE_RC_GPIO: RC_MAX})
    car = build(cfg, 'donkey3.yaml')
    run_loops(car, 3)
    signals[cfg.THROTTLE_RC_GPIO] = RC_CENTER
    run_loops(car, 2)
    # the steering channel is inverted
    assert part(car, 'steering').pulse == cfg.STEERING_LEFT_PWM
    assert part(car, 'throttle').pulse == cfg.THROTTLE_STOPPED_PWM
    tub = part(car, 'tub_writer').tub
    records = list(tub)
    shut_down(car)
    assert len(records) == 3
    assert (records[0]['user/angle'], records[0]['user/throttle']) == \
        (-1.0, 1.0)
    assert records[0]['car/accel'] == ACCEL
    assert 'user/wiper_on' in tub.manifest.inputs


def test_old_tubs_record_without_the_wiper(cfg, signals):
    car = build(cfg, 'donkey3.yaml', old=True)
    inputs = part(car, 'tub_writer').tub.manifest.inputs
    shut_down(car)
    assert 'user/wiper_on' not in inputs
    assert len(inputs) == 13


def test_wiper_channel_wipes_the_last_second(cfg, signals):
    signals[cfg.THROTTLE_RC_GPIO] = RC_MAX
    car = build(cfg, 'donkey3.yaml')
    run_loops(car, 30)
    # the wiper acts after its default of 4 loops
    signals[cfg.DATA_WIPER_RC_GPIO] = RC_MAX
    run_loops(car, 4)
    alive = len(part(car, 'tub_writer').tub)
    shut_down(car)
    assert alive == 34 - HZ
    assert car.vehicle.mem['user/wiper_triggered'] is True


def names_of(car_plan):
    return [p.name for p in car_plan.parts]


def test_the_estop_runs_before_the_servo_and_the_esc(cfg, signals):
    names = names_of(plan(cfg, 'donkey3.yaml'))
    assert names.index('EStop') < names.index('steering')
    assert names.index('steering') + 1 == names.index('throttle')


@pytest.mark.parametrize('options, steering_key, throttle_key', [
    ({}, 'user/angle', 'throttle'),
    ({'pid': True}, 'user/angle', 'pid/throttle'),
    ({'model': True}, 'pilot/angle', 'pid/throttle')])
def test_servo_and_esc_read_the_keys_of_the_car_values(
        cfg, signals, options, steering_key, throttle_key):
    if options.get('model'):
        options = {'model': add_model(cfg)}
    car_plan = plan(cfg, 'donkey3.yaml', **options)
    parts = {p.name: p for p in car_plan.parts}
    assert parts['steering'].inputs == [steering_key]
    assert parts['throttle'].inputs == [throttle_key]
    # the estop turns the throttle of the same key into the ESC throttle
    assert parts['EStop'].inputs == [throttle_key, 'user/mode']
    assert parts['EStop'].outputs == [throttle_key, 'user/estop']
    assert parts['steering'].threaded and parts['throttle'].threaded


@pytest.mark.parametrize('car_file, options', [
    ('donkey3.yaml', {}), ('donkey3_gym.yaml', {}),
    ('donkey3_bench.yaml', {})])
def test_the_model_type_is_computed_once(cfg, signals, monkeypatch,
                                         car_file, options):
    calls = []
    real = factory.PLAN_FUNCTIONS['pilot_type']

    def counting(*arguments):
        calls.append(arguments[1:])
        return real(*arguments)
    monkeypatch.setitem(factory.PLAN_FUNCTIONS, 'pilot_type', counting)
    model = add_model(cfg, model_type='sq_mem_lap')
    build(cfg, car_file, model=model, **options)
    assert calls == [(model, None if car_file != 'donkey3_gym.yaml'
                      else 'tflite_linear')]


def test_bench_takes_the_model_type_from_the_option(cfg, signals):
    # the pilot database has no entry for this model
    model = os.path.join(cfg.MODELS_PATH, 'other.tflite')
    os.makedirs(cfg.MODELS_PATH, exist_ok=True)
    open(model, 'w').close()
    car = build(cfg, 'donkey3_bench.yaml', model=model, type='sq_imu')
    assert part(car, 'pilot').model_type == 'sq_imu'


def test_pilot_drives_by_speed(cfg, signals):
    model = add_model(cfg)
    signals[cfg.THROTTLE_RC_GPIO] = RC_MAX
    car = build(cfg, 'donkey3.yaml', model=model)
    run_loops(car, 2)
    mem = car.vehicle.mem
    assert part(car, 'pilot').received[-1][0][0, 0, 0] == IMAGE_VALUE
    assert mem['pilot/angle'] == PILOT_ANGLE * cfg.AI_ANGLE_MULT
    # mode 0: the user throttle is a speed that the PID drives to; the car
    # is slower than full speed, so the PID gives throttle
    assert mem['speed'] == cfg.MAX_SPEED
    assert mem['pid/throttle'] > 0
    assert part(car, 'throttle').pulse > cfg.THROTTLE_STOPPED_PWM
    assert 'tub_writer' not in [e['name'] for e in car.vehicle.parts]


def test_slower_loop_when_recording_with_a_pilot(cfg, signals):
    cfg.RECORD_DURING_AI = True
    cfg.FREQ_REDUCTION_WITH_AI = 0.5
    car = build(cfg, 'donkey3.yaml', model=add_model(cfg))
    shut_down(car)
    assert car.loop['rate_hz'] == HZ // 2
    assert part(car, 'EStop').car_freq == HZ // 2
    assert part(car, 'ThrottleOffSwitch')._min_loops == HZ // 2
    assert part(car, 'TubWiper')._num_records == HZ


@pytest.mark.parametrize('car_file', ['donkey3.yaml', 'donkey3_led.yaml'])
def test_verbose_is_a_drive_option_of_the_car(car_file):
    # donkey drive adds --verbose to every car, none declares it
    path = template(car_file)
    assert 'verbose' not in load_car_file(path).get('options', {})
    assert parse_options(path, [])['verbose'] is False
    assert parse_options(path, ['--verbose'])['verbose'] is True


# --- the other commands ---------------------------------------------------

def test_calibrate_prints_the_rc_values(cfg, signals, capsys):
    signals.update({cfg.STEERING_RC_GPIO: RC_MAX,
                    cfg.THROTTLE_RC_GPIO: RC_MIN})
    car = build(cfg, 'donkey3_calibrate.yaml')
    run_loops(car, 1)
    assert capsys.readouterr().out.splitlines()[-1] == (
        'angle = -1.000, steering_on = +1.000, throttle = -1.000, '
        'throttle_on = +1.000, wiper = -1.000, wiper_on = +0.000')
    assert car.loop['rate_hz'] == 10


def test_stream_sends_the_camera_image(cfg, signals):
    car = build(cfg, 'donkey3_stream.yaml')
    run_loops(car, 1)
    image, = part(car, 'FrameStreamer').received[-1]
    assert image[0, 0, 0] == IMAGE_VALUE
    assert part(car, 'FrameStreamer').kwargs == \
        {'host': cfg.PC_HOSTNAME, 'port': cfg.FPV_PORT}


def test_led_runs_at_the_normal_log_level(cfg, signals, keep_log_level):
    level = keep_log_level.level
    car = build(cfg, 'donkey3_led.yaml')
    run_loops(car, 240)
    assert part(car, 'LEDStatus').received[-1] == (0, True, False)
    assert keep_log_level.level == level
    assert car.loop == {'rate_hz': 40, 'max_loop_count': 2000}


def test_bench_runs_the_lap_pilot(cfg, signals, keep_log_level):
    level = keep_log_level.level
    model = add_model(cfg, model_type='sq_mem_lap')
    car = build(cfg, 'donkey3_bench.yaml', model=model)
    run_loops(car, 1)
    pilot = part(car, 'pilot')
    assert pilot.model_type == 'tflite_sq_mem_lap'
    assert pilot.received[-1][1] == [1.0, 1.0, 1.0]
    # without --verbose the level stays, so a logging.conf still applies
    assert keep_log_level.level == level


def test_bench_crops_like_the_model_was_trained(cfg, signals,
                                                keep_log_level):
    model = add_model(cfg, TRANSFORMATIONS=['CROP'], ROI_CROP_TOP=20)
    car = build(cfg, 'donkey3_bench.yaml', model=model)
    run_loops(car, 1)
    image, = part(car, 'pilot').received[-1]
    assert image[:20].max() == 0 and image[20:].min() == IMAGE_VALUE


def test_gym_drives_the_simulator_from_the_web_controller(cfg, signals,
                                                          keep_log_level):
    # a level set here, as the root level other tests leave behind varies
    keep_log_level.setLevel(logging.WARNING)
    car = build(cfg, 'donkey3_gym.yaml')
    web = part(car, 'LocalWebController')
    web.angle, web.throttle = 0.3, 0.6
    run_loops(car, 3)
    records = list(part(car, 'tub_writer').tub)
    part(car, 'tub_writer').shutdown()
    gym = part(car, 'donkey_gym')
    assert gym.received[1:] == [(0.3, 0.6), (0.3, 0.6)]
    assert gym.kwargs['conf']['log_level'] == logging.WARNING
    assert gym.kwargs['respawn_on_game_over'] is False
    assert len(records) == 3
    # the simulator moves 0.1 m per loop, counted from the first position
    assert records[-1]['car/distance'] == pytest.approx(0.2)


def test_gym_pilot_is_reset_at_game_over(cfg, signals, keep_log_level):
    model = add_model(cfg, model_type='sq_mem_lap')
    car = build(cfg, 'donkey3_gym.yaml', model=model, random=True)
    web = part(car, 'LocalWebController')
    web.mode = 'local'
    run_loops(car, 3)
    pilot = part(car, 'pilot')
    gym = part(car, 'donkey_gym')
    assert pilot.model_type == 'tflite_sq_mem_lap'
    assert pilot.resets == 1
    assert gym.received[-1] == (PILOT_ANGLE, PILOT_THROTTLE)
    assert gym.kwargs['respawn_on_game_over'] is True
    lap_pct = pilot.received[-1][1]
    assert lap_pct[0] == -1 and len(lap_pct) == 3


# --- part makers and plan functions --------------------------------------

def fake_gym_class(monkeypatch, made):
    """ The DonkeyGymEnv class, made to keep its arguments only. """
    dgym = importlib.import_module('donkeycar.parts.dgym')
    monkeypatch.setattr(dgym.DonkeyGymEnv, '__init__',
                        lambda self, **kwargs: made.append(kwargs))
    return dgym


def test_donkey_gym_starts_a_simulator_only_if_none_answers(monkeypatch):
    made = []
    dgym = fake_gym_class(monkeypatch, made)
    for listening in (True, False):
        monkeypatch.setattr(dgym, 'is_listening',
                            lambda host, port: listening)
        dgym.DonkeyGymEnv.at_host(loop_hz=20, sim_path='remote', host='h')
    assert [m['new_sim'] for m in made] == [False, True]
    with pytest.raises(ValueError, match='Sim needs 20Hz'):
        dgym.DonkeyGymEnv.at_host(loop_hz=40, sim_path='remote')


def test_donkey_gym_type_makes_a_donkey_gym_env():
    dgym = importlib.import_module('donkeycar.parts.dgym')
    type_name = GYM_TYPE
    assert factory.part_class(type_name) is dgym.DonkeyGymEnv


@pytest.mark.parametrize('arguments, listening_at', [
    ({}, (SIM_HOST, SIM_PORT)),    # the defaults of the simulator
    ({'host': 'h', 'port': PORT}, ('h', PORT)),
])
def test_donkey_gym_looks_for_a_simulator_at_the_host(
        monkeypatch, arguments, listening_at):
    made, asked = [], []
    dgym = fake_gym_class(monkeypatch, made)
    monkeypatch.setattr(dgym, 'is_listening',
                        lambda host, port: asked.append((host, port)))
    dgym.DonkeyGymEnv.at_host(sim_path='remote', **arguments)
    assert asked == [listening_at]
    assert made == [dict(sim_path='remote', new_sim=True, **arguments)]


@pytest.mark.parametrize('hide_cuda, hidden', [(True, [True]), (False, [])])
def test_donkey_gym_hides_the_cuda_devices_only_if_asked(
        monkeypatch, hide_cuda, hidden):
    calls = []
    dgym = fake_gym_class(monkeypatch, [])
    monkeypatch.setattr(dgym, 'is_listening', lambda host, port: True)
    monkeypatch.setattr('donkeycar.utils.hide_cuda_devices',
                        lambda: calls.append(True))
    dgym.DonkeyGymEnv.at_host(sim_path='remote', hide_cuda=hide_cuda)
    assert calls == hidden


@pytest.mark.parametrize('arguments', [{}, {'loop_hz': None}])
def test_donkey_gym_without_a_loop_rate_skips_the_rate_check(
        monkeypatch, arguments):
    made = []
    dgym = fake_gym_class(monkeypatch, made)
    monkeypatch.setattr(dgym, 'is_listening', lambda host, port: True)
    dgym.DonkeyGymEnv.at_host(sim_path='remote', host='h', **arguments)
    assert [(m['host'], m['new_sim']) for m in made] == [('h', False)]


def test_pilot_creator_loads_the_model(monkeypatch):
    loaded = []

    class Model:
        def load(self, path):
            loaded.append(path)
    monkeypatch.setattr('donkeycar.utils.get_model_by_type',
                        lambda model_type, cfg: Model())
    made = creators.pilot(None, model_type='linear', model_path='m.tflite')
    assert isinstance(made, Model)
    assert loaded == ['m.tflite']


def test_plan_functions_use_the_pilot_database(cfg):
    add_model(cfg, model_type='sq_imu', TRANSFORMATIONS=['CROP'])
    path = os.path.join(cfg.MODELS_PATH, 'pilot_1.tflite')
    assert cfg.TRANSFORMATIONS != ['CROP']
    assert creators.pilot_type(cfg, path, 'linear') == 'tflite_sq_imu'
    # the type lookup takes the training settings of the model into cfg
    assert cfg.TRANSFORMATIONS == ['CROP']
    assert creators.pilot_type(cfg, 'other.tflite', 'linear') == 'linear'
    assert creators.pilot_uses_lap_pct(cfg, 'tflite_sq_mem_lap') is True
    assert creators.pilot_uses_lap_pct(cfg, 'tflite_linear') is False


def test_digital_output_follows_the_sign_of_its_input(monkeypatch):
    from donkeycar.parts import actuator
    monkeypatch.setattr(actuator, 'output_pin_by_id', FakeOutput)
    output = actuator.DigitalOutput(gpio='PICO.BCM.2')
    for value in (0.5, 0.0, -0.3):
        output.run(value)
    assert output.pin.states == [True, False, False]


def test_is_listening_tells_an_open_port_from_a_closed_one():
    import socket
    dgym = importlib.import_module('donkeycar.parts.dgym')
    with socket.socket() as server:
        server.bind(('127.0.0.1', 0))
        server.listen(1)
        port = server.getsockname()[1]
        assert dgym.is_listening('127.0.0.1', port) is True
    assert dgym.is_listening('127.0.0.1', port) is False
