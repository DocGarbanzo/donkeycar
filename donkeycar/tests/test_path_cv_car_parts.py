"""
Parts, class methods and functions that took over what path_follow.py and
cv_control.py did with lambdas, closures and part objects passed to other
parts, so path_follow.yaml and cv_control.yaml can wire them through
memory.
"""
import importlib
import logging
import sys
from types import SimpleNamespace
from unittest import mock

import pytest
from simple_pid import PID

from donkeycar.assembly import factory
from donkeycar.parts.gps import GpsPlayerControl
from donkeycar.parts.line_follower import (
    LineFollower, check_colour_camera, colour_camera_error, cv_controller)
from donkeycar.parts.mighty import DriveTelemetryLog, check_pose_settings
from donkeycar.parts.open_path import LookAheadPilot, PilotStopGate
from donkeycar.parts.path import (
    PID_Pilot, CsvThrottlePath, OriginOffset, PathControls)
from donkeycar.parts.transform import (
    Length, PIDController, RealsensePosToXY)

#: a straight path along x, recorded at throttle 0.4
POINTS = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]


def recorded_path():
    path = CsvThrottlePath(min_dist=0.5)
    for x, y in POINTS:
        path.run(True, x, y, 0.4)
    return path


def controls(tmp_path, path=None, filename='path.csv'):
    origin = OriginOffset()
    return PathControls(path or recorded_path(), origin,
                        str(tmp_path / filename)), origin


def test_save_writes_the_recorded_points(tmp_path):
    part, _ = controls(tmp_path)
    assert part.run(1.0, None, None, None) == (True, False, False, False)
    lines = (tmp_path / 'path.csv').read_text().splitlines()
    assert lines == ['0.0, 0.0, 0.4', '1.0, 0.0, 0.4', '2.0, 0.0, 0.4']


def test_an_empty_path_is_not_saved(tmp_path):
    part, _ = controls(tmp_path, path=CsvThrottlePath())
    assert part.run(1.0, None, None, None) == (False, False, False, False)
    assert not (tmp_path / 'path.csv').exists()


def test_a_saved_path_is_loaded_when_made_and_reported_once(tmp_path):
    saver, _ = controls(tmp_path)
    saver.save()
    path = CsvThrottlePath()
    loader, _ = controls(tmp_path, path=path)
    assert path.get_xy() == POINTS
    assert loader.run(None, None, None, None) == (False, True, False, False)
    assert loader.run(None, None, None, None) == (False, False, False, False)


def test_load_without_a_file_loads_nothing(tmp_path):
    path = CsvThrottlePath()
    part, _ = controls(tmp_path, path=path)
    assert part.run(None, 1.0, None, None) == (False, False, False, False)
    assert path.get_xy() == []


def test_erase_clears_the_path_and_resets_the_origin(tmp_path):
    path = recorded_path()
    part, origin = controls(tmp_path, path=path)
    assert part.run(None, None, 1.0, None) == (False, False, True, False)
    assert path.get_xy() == []
    # the next pose becomes the origin
    assert origin.run(3.0, 4.0, 7) == (0.0, 0.0, None)


def test_reset_origin_keeps_the_path(tmp_path):
    part, origin = controls(tmp_path)
    assert part.run(None, None, None, 1.0) == (False, False, False, True)
    assert part.path.get_xy() == POINTS
    assert origin.run(3.0, 4.0, 7) == (0.0, 0.0, None)
    assert origin.run(4.0, 6.0, 7) == (1.0, 2.0, 7)


def test_the_pid_pilot_steers_against_the_cross_track_error():
    """ PIDController.run takes a setpoint and a feedback since the PID
    controller learned both; the path pilot still passed one value. """
    pilot = PID_Pilot(PIDController(p=-0.5), throttle=0.5, min_throttle=0.3)
    steering, throttle = pilot.run(0.2, [0.4], 0)
    assert steering == pytest.approx(0.1)
    assert throttle == 0.4


def gps_player():
    player = mock.MagicMock()
    player.stop.return_value = player
    return player


@pytest.mark.parametrize('events, calls', [
    ((True, False, False, False), ['nmea.save()']),
    ((False, True, False, False), ['stop()', 'nmea.load()', 'start()']),
    ((False, False, True, False), ['stop()', 'nmea.reset()']),
    ((False, False, False, True), ['start()']),
    ((False, False, False, False), []),
])
def test_the_gps_sentences_follow_the_path(events, calls):
    player = gps_player()
    GpsPlayerControl(player).run(*events)
    assert [str(c).removeprefix('call.') for c in player.mock_calls] == calls


def test_length_counts_the_path_points():
    assert Length().run(POINTS) == 3
    assert Length().run(None) == 0


def test_the_t265_position_becomes_top_down_x_and_y():
    pos = SimpleNamespace(x=1.0, y=5.0, z=-2.0)
    assert RealsensePosToXY().run(pos) == (2.0, -1.0)


def test_the_lookahead_pilot_reports_its_stop():
    pilot = LookAheadPilot(max_error=0.5, report_stopped=True)
    route = [(0.0, 0.0), (5.0, 0.0)]
    assert pilot.run(route, 0.0, 0.0, 'local', None)[3] is False
    # two metres off the route stops the car, until manual mode rearms
    assert pilot.run(route, 1.0, 2.0, 'local', 0) == (0.0, 0.0, 0, True)
    assert pilot.run(route, 0.0, 0.0, 'user', 0) == (0.0, 0.0, None, False)


def test_the_lookahead_pilot_gives_three_values_by_default():
    assert len(LookAheadPilot().run([(0, 0), (5, 0)], 0, 0, 'local', None)) \
        == 3


@pytest.mark.parametrize('mode, stopped, expected', [
    ('local', True, (0.0, 0.0)),
    ('local_angle', True, (0.0, 0.0)),
    ('user', True, (0.3, 0.4)),
    ('local', False, (0.3, 0.4)),
])
def test_the_stop_gate_stops_while_the_pilot_stopped(mode, stopped,
                                                     expected):
    assert PilotStopGate().run(mode, stopped, 0.3, 0.4) == expected


def test_drive_telemetry_logs_at_its_interval_or_on_steering(caplog):
    log = DriveTelemetryLog(interval=0.2)
    args = ['local', 1.0, 2.0, 0.1, True]
    times = iter([10.0, 10.1, 10.15, 10.3])
    with mock.patch('donkeycar.parts.mighty.time.monotonic',
                    lambda: next(times)), \
            caplog.at_level(logging.INFO, 'donkeycar.parts.mighty'):
        log.run(*args, 0.0, 0.5, {})   # first: logged
        log.run(*args, 0.0, 0.5, {})   # 0.1 s later, same steering
        log.run(*args, 0.2, 0.5, {})   # steering changed: logged
        log.run(*args, 0.2, 0.5, {})   # 0.15 s after the last log
    steering = [r.args[6] for r in caplog.records
                if r.msg.startswith('DriveTelemetry')]
    assert steering == [0.0, 0.2]


def test_the_retired_mighty_gps_source_is_refused():
    check_pose_settings(SimpleNamespace())
    with pytest.raises(ValueError, match='HAVE_MIGHTY'):
        check_pose_settings(SimpleNamespace(GPS_SOURCE='mighty'))


def line_follower_config(**settings):
    values = dict(
        OVERLAY_IMAGE=False, SCAN_Y=0, SCAN_HEIGHT=1,
        COLOR_THRESHOLD_LOW=(0, 50, 50), COLOR_THRESHOLD_HIGH=(50, 255, 255),
        TARGET_PIXEL=None, TARGET_THRESHOLD=10, CONFIDENCE_THRESHOLD=0.0,
        THROTTLE_INITIAL=0.15, THROTTLE_MAX=0.3, THROTTLE_MIN=0.15,
        THROTTLE_STEP=0.01, CAMERA_TYPE='PICAM', IMAGE_DEPTH=3,
        DONKEY_GYM=False)
    values.update(settings)
    return SimpleNamespace(**values)


def test_line_follower_steps_the_throttle_by_cv_throttle_step():
    """ With the central config CV_THROTTLE_STEP, not the THROTTLE_STEP
    of the max throttle buttons; an older config has only THROTTLE_STEP. """
    import numpy as np
    image = np.zeros((1, 20, 3), dtype=np.uint8)
    image[0, 5] = (255, 255, 0)     # a yellow pixel on the scan line
    central = LineFollower(PID(), line_follower_config(CV_THROTTLE_STEP=0.05))
    older = LineFollower(PID(), line_follower_config())
    assert central.run(image)[1] == pytest.approx(0.2)
    assert older.run(image)[1] == pytest.approx(0.16)


def test_a_monochrome_camera_is_refused_for_the_line_follower():
    with pytest.raises(ValueError, match='"MIGHTY" is a monochrome camera'):
        check_colour_camera(line_follower_config(CAMERA_TYPE='MIGHTY'))
    with pytest.raises(ValueError, match='IMAGE_DEPTH = 1 gives greyscale'):
        check_colour_camera(line_follower_config(IMAGE_DEPTH=1))
    assert colour_camera_error(line_follower_config()) is None
    assert colour_camera_error(line_follower_config(
        IMAGE_DEPTH=1, DONKEY_GYM=True)) is None


def test_the_line_follower_class_check_refuses_a_monochrome_camera():
    LineFollower.check(line_follower_config())
    with pytest.raises(ValueError, match='"MIGHTY" is a monochrome camera'):
        LineFollower.check(line_follower_config(CAMERA_TYPE='MIGHTY'))


def test_the_origin_offset_class_check_refuses_the_mighty_gps_source():
    OriginOffset.check(SimpleNamespace(GPS_SOURCE='serial'))
    with pytest.raises(ValueError, match='HAVE_MIGHTY'):
        OriginOffset.check(SimpleNamespace(GPS_SOURCE='mighty'))


def test_the_cv_controller_makes_the_named_class():
    pid = PID()
    cfg = line_follower_config()
    made = cv_controller(cfg=cfg, pid=pid,
                         module='donkeycar.parts.line_follower',
                         class_name='LineFollower')
    assert isinstance(made, LineFollower)
    assert made.pid is pid


class NoPidController:
    """ A custom cv controller that does not keep its PID controller. """
    def __init__(self, pid, cfg):
        pass


def test_the_cv_controller_needs_the_pid_kept():
    with pytest.raises(ValueError, match='NoPidController must keep its PID '
                                         'controller as the attribute pid'):
        cv_controller(cfg=line_follower_config(), pid=PID(),
                      module=__name__, class_name='NoPidController')


#: the type of the T265 part in car yaml files
T265_TYPE = 'realsense2.RS_T265.from_config'


@pytest.fixture
def realsense2(monkeypatch):
    """ The Realsense module, with its library pyrealsense2 as a mock; the
    module is dropped again, so no later test sees the mock library. """
    monkeypatch.setitem(sys.modules, 'pyrealsense2', mock.MagicMock())
    monkeypatch.delitem(sys.modules, 'donkeycar.parts.realsense2',
                        raising=False)
    module = importlib.import_module('donkeycar.parts.realsense2')
    yield module
    sys.modules.pop('donkeycar.parts.realsense2', None)


def test_the_t265_type_makes_an_rs_t265(realsense2):
    assert factory.part_class(T265_TYPE) is realsense2.RS_T265


def test_the_t265_from_config_needs_the_odometry_calibration(
        tmp_path, realsense2):
    cfg = SimpleNamespace(HAVE_ODOM=True,
                          WHEEL_ODOM_CALIB=str(tmp_path / 'absent.json'))
    with pytest.raises(FileNotFoundError, match='absent.json'):
        factory.make(T265_TYPE, {'cfg': cfg})


@pytest.mark.parametrize('have_odom, existing, expected', [
    (False, False, None),    # no odometry: the file is not read
    (True, True, 'file'),    # odometry and a file: its path
])
def test_the_t265_from_config_passes_the_calibration(
        tmp_path, realsense2, have_odom, existing, expected):
    calibration = tmp_path / 'calibration.json'
    if existing:
        calibration.write_text('{}')
    cfg = SimpleNamespace(HAVE_ODOM=have_odom,
                          WHEEL_ODOM_CALIB=str(calibration))
    with mock.patch.object(realsense2.RS_T265, '__init__',
                           return_value=None) as init:
        made = factory.make(T265_TYPE, {'cfg': cfg})
    assert isinstance(made, realsense2.RS_T265)
    init.assert_called_once_with(
        image_output=False,
        calib_filename=str(calibration) if expected else None)


def test_reloading_a_path_replaces_its_throttles(tmp_path):
    filename = str(tmp_path / 'path.csv')
    recorded_path().save(filename)
    path = CsvThrottlePath()
    assert path.load(filename) and path.load(filename)
    assert path.path == POINTS
    assert path.throttles == [0.4] * len(POINTS)
