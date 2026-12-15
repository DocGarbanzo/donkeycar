"""
The car of donkeycar/templates/path_follow.yaml: its loop for the option
and config combinations the path_follow template supports, and the car
built and driven with a mock camera, a scripted gamepad, a pose written
into memory and a recording drivetrain: it records and saves a path, loads
it at start and follows it, and stops where its pilot stops.
"""
import logging
import os

import pytest

from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.controls import AdjustPid
from donkeycar.parts.controls import mapping as behaviors
from donkeycar.parts.controls.device import ControlChange
from donkeycar.parts.controls.factory import DEFAULT_BEHAVIOR_MAPS
from donkeycar.parts.path import CTE, PID_Pilot, CsvThrottlePath
from donkeycar.tests.drive_harness import (
    RecordingDrivetrain, build_yaml, load_template_config, plan_yaml,
    run_passes, set_web_mode, unwritten)
from donkeycar.tests.fake_js import FakeInputController

PATH_FOLLOW_YAML = os.path.join(TEMPLATES_PATH, 'path_follow.yaml')
#: the buttons of the fake gamepad bound to the path behaviors
BUTTONS = {behaviors.SAVE_PATH: 'save', behaviors.LOAD_PATH: 'load',
           behaviors.ERASE_PATH: 'erase', behaviors.RESET_ORIGIN: 'origin',
           behaviors.INCREASE_PID_P: 'more_p'}
#: JOYSTICK_MAX_THROTTLE of the central config
SCALE = 0.5
#: a straight path along x, recorded at throttle 0.6
PATH_LINES = ['0.0, 0.0, 0.6', '1.0, 0.0, 0.6', '2.0, 0.0, 0.6',
              '3.0, 0.0, 0.6', '4.0, 0.0, 0.6']


def plan_of(car_dir, options=None, **settings):
    return plan_yaml(PATH_FOLLOW_YAML, car_dir, options, **settings)


@pytest.mark.parametrize('options, settings, expected', [
    ({}, {}, []),
    ({'js': True}, {'CONTROLLER_TYPE': 'pigpio_rc'}, []),
    ({}, {'AUTO_RECORD_ON_THROTTLE': False}, []),
    ({}, {'PATH_CLOSED': False}, []),
    ({}, {'PATH_USE_LOOKAHEAD': True, 'PATH_CLOSED': False}, []),
    ({}, {'HAVE_ODOM': True, 'HAVE_IMU': True}, []),
    ({}, {'HAVE_T265': True}, []),
    # the T265 reads a wheel speed the odometry does not write, as before
    ({}, {'HAVE_T265': True, 'HAVE_ODOM': True}, [('t265', 'enc/vel_m_s')]),
    ({}, {'HAVE_GPS': True, 'GPS_NMEA_PATH': 'nmea.csv'}, []),
    ({}, {'HAVE_GPS': True, 'USE_FUSION': True, 'HAVE_IMU': True}, []),
    # the fusion needs the IMU
    ({}, {'HAVE_GPS': True, 'USE_FUSION': True},
     [('identity_quaternion', 'imu/accel'), ('EKFFusion', 'imu/accel'),
      ('EKFFusion', 'imu/gyro')]),
    ({}, {'HAVE_MIGHTY': True, 'PATH_USE_LOOKAHEAD': True}, []),
    ({}, {'HAVE_MIGHTY': True, 'HAVE_GPS': True, 'USE_FUSION': True,
          'HAVE_IMU': True, 'IMU_SENSOR': 'bno08x'}, []),
    ({'camera': 'stereo'}, {'CAMERA_TYPE': 'WEBCAM'}, []),
    ({}, {'DONKEY_GYM': True}, []),
    ({}, {'DRIVE_TRAIN_TYPE': 'DC_TWO_WHEEL'}, []),
    ({}, {'USE_SSD1306_128_32': True}, []),
])
def test_inputs_that_no_part_writes(car_dir, options, settings, expected):
    assert unwritten(plan_of(car_dir, options, **settings)) == expected


def names(plan):
    return [part.name for part in plan.parts]


def test_the_pid_pilot_or_the_lookahead_pilot(car_dir):
    pid = plan_of(car_dir)
    assert [pid.type_of(p) for p in pid.parts
            if p.name in ('cte', 'pilot')] == ['path.CTE', 'path.PID_Pilot']
    open_pid = plan_of(car_dir, PATH_CLOSED=False)
    assert [open_pid.type_of(p) for p in open_pid.parts
            if p.name in ('cte', 'pilot')] \
        == ['open_path.OpenPathCTE', 'path.PID_Pilot']
    lookahead = plan_of(car_dir, PATH_USE_LOOKAHEAD=True)
    assert 'cte' not in names(lookahead)
    gate = names(lookahead).index('PilotStopGate')
    assert names(lookahead)[gate - 1] == 'DriveMode'


def test_the_gps_sentences_follow_the_path_only_with_playback(car_dir):
    gps = dict(HAVE_GPS=True, GPS_NMEA_PATH='nmea.csv')
    assert 'GpsPlayerControl' in names(plan_of(car_dir, **gps))
    for other in [dict(USE_FUSION=True, HAVE_IMU=True),
                  dict(HAVE_MIGHTY=True)]:
        assert 'GpsPlayerControl' not in names(
            plan_of(car_dir, **gps, **other))
    assert 'GpsPlayerControl' not in names(plan_of(car_dir, HAVE_GPS=True))


def test_the_mighty_pose_comes_before_the_camera(car_dir):
    plan = plan_of(car_dir, HAVE_MIGHTY=True, CAMERA_TYPE='MIGHTY')
    order = names(plan)
    assert order.index('MightyPose') < order.index('camera') \
        < order.index('origin_offset')


@pytest.fixture
def car(car_dir):
    """ The central config with a scripted gamepad whose buttons drive
    the path behaviors and P gain; D and I off so the steering does not
    depend on the time between passes. """
    behavior_map = dict(DEFAULT_BEHAVIOR_MAPS['xbox'])
    behavior_map.update({behavior: f'/event/button/{button}/press'
                         for behavior, button in BUTTONS.items()})
    logging.disable(logging.WARNING)
    yield load_template_config(
        str(car_dir), PATH_FOLLOW_YAML, CONTROLLER_TYPE='xbox',
        CONTROLLER_BEHAVIOR_MAP=behavior_map, WEB_CONTROL_PORT=0,
        PID_I=0.0, PID_D=0.0)
    logging.disable(logging.NOTSET)


def build(cfg, pad):
    drivetrain = RecordingDrivetrain()
    return build_yaml(PATH_FOLLOW_YAML, cfg, drivetrain, pad), drivetrain


def at(vehicle, x, y, *changes, pad=None):
    """ A step that puts the car at (x, y) and feeds the gamepad. """
    def step():
        vehicle.mem.put(['pos/x', 'pos/y'], (x, y))
        pad.changes.extend(changes)
    return step


def press(button):
    return [ControlChange(button=button, button_state=1),
            ControlChange(button=button, button_state=0)]


def part_of(parts, part_type):
    return next(p for p in parts if type(p) is part_type)


def test_driving_records_a_path_and_the_save_button_saves_it(car,
                                                             car_dir):
    """ Throttle forward records (AUTO_RECORD_ON_THROTTLE) a point each
    PATH_MIN_DIST; the web page counts them; save writes the file. """
    pad = FakeInputController()
    vehicle, drivetrain = build(car, pad)
    forward = ControlChange(axis='right_stick_vert', axis_value=-1.0)
    steps = [at(vehicle, 0.0, 0.0, forward, pad=pad)]
    steps += [at(vehicle, 0.5 * i, 0.0, pad=pad) for i in range(1, 5)]
    steps += [at(vehicle, 2.0, 0.0, *press('save'), pad=pad)]
    parts = run_passes(vehicle, steps)
    path = part_of(parts, CsvThrottlePath)
    # recording starts in the pass after the throttle, at x = 0.5
    assert path.get_xy() == [(0.5, 0.0), (1.0, 0.0), (1.5, 0.0), (2.0, 0.0)]
    assert vehicle.mem['tub/num_records'] == 4
    assert (car_dir / 'donkey_path.csv').read_text().splitlines() == [
        f'{x}, 0.0, {SCALE}' for x in (0.5, 1.0, 1.5, 2.0)]
    assert drivetrain.received == [(0.0, SCALE)] * 6


def write_path(car_dir):
    (car_dir / 'donkey_path.csv').write_text('\n'.join(PATH_LINES) + '\n')


def test_the_pilot_follows_the_path_loaded_at_start(car, car_dir):
    """ The PID pilot steers by PID_P times the cross track error of the
    loaded path and drives its recorded throttle. """
    write_path(car_dir)
    pad = FakeInputController()
    vehicle, drivetrain = build(car, pad)
    run_passes(vehicle, [at(vehicle, 1.5, 0.2, pad=pad)], on_start=set_web_mode)
    points = [(float(i), 0.0) for i in range(5)]
    cte, _ = CTE(look_ahead=car.PATH_LOOK_AHEAD,
                 look_behind=car.PATH_LOOK_BEHIND,
                 num_pts=car.PATH_SEARCH_LENGTH).run(points, 1.5, 0.2)
    assert cte != 0.0
    steering, throttle = drivetrain.received[-1]
    assert steering == pytest.approx(-car.PID_P * cte)
    assert throttle == pytest.approx(0.6 * car.AI_THROTTLE_MULT)


def test_erase_clears_the_path_and_load_brings_it_back(car, car_dir):
    """ The path part runs before the path controls, so the web page's
    count shows a change one pass later. """
    write_path(car_dir)
    pad = FakeInputController()
    vehicle, _ = build(car, pad)
    counts = []

    def count():
        counts.append(vehicle.mem['tub/num_records'])

    steps = [at(vehicle, 1.0, 0.0, *press('erase'), pad=pad),
             at(vehicle, 1.0, 0.0, pad=pad), count,
             at(vehicle, 1.0, 0.0, *press('load'), pad=pad),
             at(vehicle, 1.0, 0.0, pad=pad), count]
    run_passes(vehicle, steps)
    assert counts == [0, len(PATH_LINES)]


def test_the_tuning_button_trims_the_pilot_pid(car):
    car.PID_P = 0.5
    pad = FakeInputController()
    vehicle, _ = build(car, pad)
    parts = run_passes(vehicle, [at(vehicle, 0.0, 0.0, *press('more_p'),
                                    pad=pad)])
    pid = part_of(parts, PID_Pilot).pid
    assert all(p.pid is pid for p in parts if isinstance(p, AdjustPid))
    assert pid.Kp == pytest.approx(0.5 + car.PID_P_DELTA)


def test_the_lookahead_pilots_stop_holds_against_the_user_throttle(car,
                                                                  car_dir):
    """ In local_angle mode DriveMode takes the user throttle; the car
    stops anyway while the pilot has stopped, here as it is further than
    PATH_MAX_ERROR_METERS off the path. """
    car.PATH_USE_LOOKAHEAD = True
    car.PATH_CLOSED = False
    write_path(car_dir)
    pad = FakeInputController()
    vehicle, drivetrain = build(car, pad)

    def assisted(parts):
        set_web_mode(parts, 'local_angle')

    forward = ControlChange(axis='right_stick_vert', axis_value=-1.0)
    run_passes(vehicle, [at(vehicle, 1.0, 2.0, forward, pad=pad)],
               on_start=assisted)
    assert vehicle.mem['pilot/stopped'] is True
    assert vehicle.mem['user/throttle'] == SCALE
    assert drivetrain.received == [(0.0, 0.0)]
