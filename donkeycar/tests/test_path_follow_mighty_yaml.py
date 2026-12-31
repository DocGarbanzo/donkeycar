"""
The Mighty camera's pose in the car of path_follow.yaml, with the Mighty
SDK mocked: the checks test_path_follow_mighty.py makes of path_follow.py,
made of the car yaml file.  Cars with GPS are checked in their plan, as
building them needs a serial port.
"""
import logging
import os
import re
from unittest import mock

import pytest

from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.camera import CameraError
from donkeycar.parts.mighty import (
    MightyCamera, MightyLink, MightyPose, MightyPoseTransform, PoseDriveGate,
    PoseRecordingGate)
from donkeycar.parts.open_path import LookAheadPilot
from donkeycar.parts.path import OriginOffset
from donkeycar.tests.drive_harness import (
    RecordingDrivetrain, build_yaml, load_template_config)

PATH_FOLLOW_YAML = os.path.join(TEMPLATES_PATH, 'path_follow.yaml')
URL = 'http://192.168.7.1'


@pytest.fixture
def sdk(mighty_sdk):
    return mighty_sdk


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    """ A Mighty pose car with the pure pursuit pilot on an open path. """
    monkeypatch.chdir(tmp_path)
    logging.disable(logging.WARNING)
    yield load_template_config(
        str(tmp_path), HAVE_MIGHTY=True,
        PATH_USE_LOOKAHEAD=True, PATH_CLOSED=False,
        USE_JOYSTICK_AS_DEFAULT=False, WEB_CONTROL_PORT=0,
        MIGHTY_LOG_DIRECTORY=str(tmp_path))
    logging.disable(logging.NOTSET)


def mighty_camera(cfg, sdk):
    sdk.frames = True
    cfg.CAMERA_TYPE = 'MIGHTY'
    cfg.IMAGE_W, cfg.IMAGE_H, cfg.IMAGE_DEPTH = 160, 100, 1
    cfg.CAMERA_FRAMERATE = 12
    cfg.BGR2RGB = False


@pytest.fixture
def built(cfg, sdk):
    """ Builds the car; shuts its Mighty parts down after the test. """
    vehicles = []

    def build():
        vehicles.append(build_yaml(PATH_FOLLOW_YAML, cfg,
                                   RecordingDrivetrain()))
        return vehicles[-1].parts

    yield build
    for entry in (e for v in vehicles for e in v.parts):
        if isinstance(entry['part'], (MightyPose, MightyCamera)):
            entry['part'].shutdown()


def entry_of(parts, part_type):
    return next(e for e in parts if isinstance(e['part'], part_type))


def test_mighty_without_gps_drives_native_pose_and_safety_gates(built):
    parts = built()
    assert not any(key.startswith('gps/') for e in parts
                   for key in e['outputs'])
    reader = entry_of(parts, MightyPose)
    transform = entry_of(parts, MightyPoseTransform)
    assert transform['outputs'] == ['pos/x', 'pos/y', 'pos/angle',
                                    'mighty/valid']
    origin = entry_of(parts, OriginOffset)
    assert parts.index(transform) < parts.index(origin)
    pilot = entry_of(parts, LookAheadPilot)
    assert pilot['inputs'][-2:] == ['mighty/valid', 'pos/angle']
    assert pilot['part'].require_heading
    record = entry_of(parts, PoseRecordingGate)
    drive = entry_of(parts, PoseDriveGate)
    assert record['inputs'] == ['recording', 'mighty/valid']
    assert drive['inputs'][-1] == 'mighty/valid'
    # feed a raw pose through the reader and transform the yaml made
    reader['part'].client.is_connected.return_value = True
    reader['part'].on_pose(dict(timestamp_ns=100, position_m=[3, 4, 0],
                                orientation_xyzw=[0, 0, 0, 1], confidence=1))
    raw, fresh, _ = reader['part'].run_threaded()
    assert transform['part'].run(raw, fresh) == (3, 4, 0, True)
    reader['part'].on_reset({})
    raw, fresh, _ = reader['part'].run_threaded()
    valid = transform['part'].run(raw, fresh)[3]
    assert not record['part'].run(True, valid)
    for mode in ['local', 'local_angle']:
        assert drive['part'].run(mode, .3, .4, valid) == (0, 0)
    assert drive['part'].run('user', .3, .4, valid) == (.3, .4)


@pytest.mark.parametrize('settings, chunk', [({}, 1024),
                                              ({'MIGHTY_READ_CHUNK_BYTES':
                                                4096}, 4096)])
def test_the_read_chunk_size_reaches_the_pose_reader(cfg, sdk, built,
                                                     settings, chunk):
    for key, value in settings.items():
        setattr(cfg, key, value)
    built()
    sdk.MightyWebDevice.assert_called_once_with(base_url=URL,
                                                read_chunk_size=chunk)


def test_mighty_camera_and_pose_share_one_connection(cfg, sdk, built):
    mighty_camera(cfg, sdk)
    parts = built()
    camera = entry_of(parts, MightyCamera)
    pose = entry_of(parts, MightyPose)
    assert camera['outputs'] == ['cam/image_array']
    assert 'thread' in camera
    assert camera['part'].run_threaded().shape == (100, 160)
    assert camera['part'].client is pose['part'].client
    [client] = sdk.clients
    sdk.MightyWebDevice.assert_called_once_with(base_url=URL,
                                                read_chunk_size=1024)
    pose['part'].link.connect()  # what the reader thread does on start
    client.connect.assert_called_once()
    camera['part'].shutdown()
    client.disconnect.assert_not_called()
    pose['part'].shutdown()
    client.disconnect.assert_called_once()
    assert MightyLink._links == {}


def test_the_default_framerate_fails_with_the_rate_to_use(cfg, sdk, built):
    mighty_camera(cfg, sdk)
    cfg.CAMERA_FRAMERATE = cfg.DRIVE_LOOP_HZ
    expected = (f'CAMERA_FRAMERATE = {cfg.DRIVE_LOOP_HZ}: the camera is '
                f'sending 13.5 fps.*CAMERA_FRAMERATE = 14,')
    with pytest.raises(CameraError, match=expected):
        built()
    MightyLink._links.clear()


def test_a_failed_camera_start_closes_the_shared_stream(cfg, sdk, built):
    """ The pose reader is made first and shares the link; the camera
    opens the stream, then fails its size check. """
    mighty_camera(cfg, sdk)
    cfg.IMAGE_H = 120  # not 16:10
    with pytest.raises(CameraError,
                       match='IMAGE_W = 192 and IMAGE_H = 120'):
        built()
    [link] = MightyLink._links.values()
    [client] = sdk.clients
    client.connect.assert_called_once()
    client.disconnect.assert_called_once()  # the camera closed its stream
    assert not link.connected
    assert link.users == 1                  # the pose reader keeps its share
    assert link.connect()                   # and would reopen it on start
    link.release()


def test_the_retired_gps_source_fails_before_any_hardware(cfg, sdk):
    cfg.GPS_SOURCE = 'mighty'
    with mock.patch('donkeycar.assembly.builder.Vehicle') as vehicle, \
            pytest.raises(ValueError) as caught:
        CarBuilder(cfg, PATH_FOLLOW_YAML).build()
    assert str(caught.value) == (
        f"{PATH_FOLLOW_YAML}: part origin_offset: "
        "Mighty now uses HAVE_MIGHTY=True with MIGHTY_URL, "
        "MIGHTY_START_VIO, MIGHTY_MAX_AGE and MIGHTY_YAW_DEGREES; "
        "remove GPS_SOURCE='mighty'. HAVE_GPS is only for serial GPS.")
    sdk.MightyClient.assert_not_called()
    assert not vehicle.return_value.add.called


def plan_with_gps(cfg, tmp_path, **settings):
    cfg.HAVE_GPS = True
    cfg.GPS_NMEA_PATH = str(tmp_path / 'gps.csv')
    for key, value in settings.items():
        setattr(cfg, key, value)
    return CarBuilder(cfg, PATH_FOLLOW_YAML).plan()


def pose_writers(plan):
    return [p.entry['type'] for p in plan.parts if 'pos/x' in p.outputs]


def test_simultaneous_gps_is_separate_and_does_not_replay(cfg, tmp_path):
    plan = plan_with_gps(cfg, tmp_path)
    outputs = [key for p in plan.parts for key in p.outputs]
    assert 'gps/utm/longitude' in outputs
    assert 'gps/playing' not in outputs
    assert pose_writers(plan) == ['mighty.MightyPoseTransform',
                                  'path.OriginOffset']


def test_simultaneous_gps_fusion_cannot_overwrite_mighty(cfg, tmp_path):
    plan = plan_with_gps(cfg, tmp_path, USE_FUSION=True,
                         IMU_SENSOR='bno08x')
    outputs = [key for p in plan.parts for key in p.outputs]
    assert {'gps/fused/x', 'gps/fused/yaw'} <= set(outputs)
    assert pose_writers(plan) == ['mighty.MightyPoseTransform',
                                  'path.OriginOffset']


def test_gps_only_keeps_the_pid_pilot_and_playback(cfg, tmp_path):
    plan = plan_with_gps(cfg, tmp_path, HAVE_MIGHTY=False,
                         PATH_USE_LOOKAHEAD=False, PATH_CLOSED=True)
    types = [p.entry['type'] for p in plan.parts]
    assert 'mighty.MightyPose' not in types
    assert 'path.CTE' in types
    assert any('gps/playing' in p.outputs for p in plan.parts)
    assert any(p.inputs == ['gps/utm/longitude', 'gps/utm/latitude']
               and p.outputs == ['pos/x', 'pos/y'] for p in plan.parts)


def test_the_central_config_documents_the_mighty_camera():
    with open(os.path.join(TEMPLATES_PATH, 'config.py')) as f:
        settings = f.read()
    assert re.search(r"^# 'MIGHTY': Mighty camera", settings, re.M)


def test_the_central_config_has_the_mighty_camera_defaults(cfg):
    assert cfg.MIGHTY_CAMERA_WARMUP_SECS == 5.0
    assert cfg.MIGHTY_CAMERA_FPS_CHECK_SECS == 2.0
    assert cfg.MIGHTY_READ_CHUNK_BYTES == 1024
    assert cfg.CAMERA_FRAMERATE == cfg.DRIVE_LOOP_HZ


def test_the_mighty_camera_without_pose_has_the_link_alone(cfg, sdk, built,
                                                           tmp_path):
    mighty_camera(cfg, sdk)
    cfg.HAVE_MIGHTY = False
    cfg.HAVE_GPS = True
    cfg.GPS_NMEA_PATH = str(tmp_path / 'gps.csv')
    with mock.patch('donkeycar.parts.serial_port.SerialPort'), \
            mock.patch('donkeycar.parts.serial_port.SerialLineReader'), \
            mock.patch('donkeycar.parts.text_writer.CsvLogger'):
        parts = built()
    assert not any(isinstance(e['part'], MightyPose) for e in parts)
    assert entry_of(parts, MightyCamera)['part'].link.users == 1
