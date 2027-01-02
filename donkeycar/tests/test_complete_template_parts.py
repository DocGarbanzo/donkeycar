"""
Tests for the part wiring of the shipped car yaml files: the simulator of
common/simulator.yaml and of donkey3_gym.yaml, the IMU of common/imu.yaml
and the TRAPEZE_EDGE config keys of the central config.
"""
import itertools
import logging
import os
import sys
import types

import numpy as np
import pytest

from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import CENTRAL_CONFIG, TEMPLATES_PATH
from donkeycar.config_migration import load_file
from donkeycar.parts import cv as cv_parts
from donkeycar.parts.image_transformations import image_transformer
from .test_imu_parts import imu_module  # noqa: F401 (fixture)

# Distinct values the fake simulator reports, so a wrong key-to-value
# assignment is detected.
SIM_INFO = {'pos': (1., 2., 3.), 'speed': 4.5, 'cte': 0.6,
            'gyro': (7., 8., 9.), 'accel': (10., 11., 12.),
            'vel': (13., 14., 15.), 'lidar': [16., 17.],
            'last_lap_time': 18.5, 'lap_count': 19}
RESET_FRAME = 'reset-frame'
# Settings the conf test passes as GYM_CONF.
GYM_CONF_SETTINGS = {'body_style': 'car01', 'car_name': 'test car'}
# Level of the donkeycar logger during the conf test (logging.DEBUG).
GYM_LOG_LEVEL = 10
# Host and port the simulator car connects to by default (the defaults of
# SIM_HOST and of dgym.SIM_PORT).
SIM_HOST = '127.0.0.1'
SIM_PORT = 9091
# Expected value of each output key for the info above, in registration
# order for the key's flag.
FLAG_OUTPUTS = {
    'SIM_RECORD_LOCATION': {'pos/pos': SIM_INFO['pos'],
                            'pos/speed': SIM_INFO['speed'],
                            'pos/cte': SIM_INFO['cte']},
    'SIM_RECORD_GYROACCEL': {'gyro/gyro': SIM_INFO['gyro'],
                             'accel/accel': SIM_INFO['accel']},
    'SIM_RECORD_VELOCITY': {'vel/vel': SIM_INFO['vel']},
    'SIM_RECORD_LIDAR': {'lidar/dist_array': SIM_INFO['lidar']},
    'SIM_RECORD_LAPS': {'last_lap_time': SIM_INFO['last_lap_time'],
                        'lap_count': SIM_INFO['lap_count'],
                        'game_over': False},
}
FLAGS = list(FLAG_OUTPUTS)
# Image sizes (height, width) for the TRAPEZE_EDGE tests.
DEFAULT_HW = (120, 160)
LARGE_HW = (240, 320)
# Alternative I2C address for the IMU tests.
CUSTOM_ADDR = 0x69
DEFAULT_ADDR_BNO08X = 0x4A
DEFAULT_ADDR_MPU = 0x68


class FakeEnv:
    def reset(self):
        return RESET_FRAME, {}

    def step(self, action):
        return RESET_FRAME, 0., False, False, SIM_INFO

    def close(self):
        pass


def central_config(**settings):
    """ The central config, the shipped defaults, with the settings. """
    cfg = load_file(CENTRAL_CONFIG, os.getcwd())
    for key, value in settings.items():
        setattr(cfg, key, value)
    return cfg


def build_parts(car_file, cfg, **options):
    """ The part entries of the vehicle a car yaml file builds. """
    return CarBuilder(cfg, car_file, options).build().vehicle.parts


def include_car(tmp_path, include):
    """ A car yaml file of the one include, in tmp_path. """
    car_file = tmp_path / 'car.yaml'
    car_file.write_text(f'parts:\n  - include: {include}\n')
    return str(car_file)


@pytest.fixture
def gym_modules(monkeypatch):
    gymnasium = types.ModuleType('gymnasium')
    gymnasium.make = lambda name, conf=None: FakeEnv()
    monkeypatch.setitem(sys.modules, 'gymnasium', gymnasium)
    monkeypatch.setitem(sys.modules, 'gym_donkeycar',
                        types.ModuleType('gym_donkeycar'))
    monkeypatch.delitem(sys.modules, 'donkeycar.parts.dgym', raising=False)


def sim_cfg(**flags):
    cfg = central_config(
        DONKEY_GYM=True, DONKEY_SIM_PATH='remote', SIM_HOST='127.0.0.1',
        DONKEY_GYM_ENV_NAME='donkey-generated-track-v0', GYM_CONF={},
        SIM_ARTIFICIAL_LATENCY=0, **{f: False for f in FLAGS})
    for k, v in flags.items():
        setattr(cfg, k, v)
    return cfg


def flag_combinations():
    for n in range(len(FLAGS) + 1):
        yield from itertools.combinations(FLAGS, n)


def expected_outputs(flags):
    expected = {'cam/image_array': RESET_FRAME}
    for f in (f for f in FLAGS if f in flags):
        expected.update(FLAG_OUTPUTS[f])
    return expected


def values_of(result):
    return result if isinstance(result, list) else [result]


@pytest.mark.parametrize('flags', list(flag_combinations()),
                         ids=lambda c: '+'.join(f[11:] for f in c) or 'none')
def test_simulator_outputs_match_run_threaded(gym_modules, tmp_path, flags):
    car_file = include_car(tmp_path, 'common/simulator.yaml')
    parts = build_parts(car_file, sim_cfg(**{f: True for f in flags}))
    assert len(parts) == 1
    entry = parts[0]
    assert 'thread' in entry and entry['inputs'] == ['steering', 'throttle']
    gym = entry['part']
    gym._step()
    values = values_of(gym.run_threaded(0.1, 0.2))
    assert len(values) == len(entry['outputs'])
    assert dict(zip(entry['outputs'], values)) == expected_outputs(flags)


def test_simulator_does_nothing_without_gym(gym_modules, tmp_path):
    car_file = include_car(tmp_path, 'common/simulator.yaml')
    assert build_parts(car_file, sim_cfg(DONKEY_GYM=False)) == []


# The shipped SIM_RECORD_* defaults of the central config.
DEFAULT_SIM_FLAGS = {'SIM_RECORD_LOCATION': True,
                     'SIM_RECORD_GYROACCEL': False,
                     'SIM_RECORD_VELOCITY': True,
                     'SIM_RECORD_LIDAR': False, 'SIM_RECORD_LAPS': True}


def test_simulator_of_the_default_config_records_location_vel_laps(
        gym_modules, tmp_path):
    # the shipped SIM_RECORD_* defaults, which a car without these
    # settings in its myconfig.py gets
    car_file = include_car(tmp_path, 'common/simulator.yaml')
    cfg = central_config(DONKEY_GYM=True, DONKEY_SIM_PATH='remote',
                         GYM_CONF={})
    entry = build_parts(car_file, cfg)[0]
    flags = [f for f, on in DEFAULT_SIM_FLAGS.items() if on]
    assert entry['outputs'] == list(expected_outputs(flags))
    assert entry['part'].record_laps is True
    entry['part']._step()
    values = values_of(entry['part'].run_threaded(0.1, 0.2))
    assert dict(zip(entry['outputs'], values)) == expected_outputs(flags)


def test_default_config_records_location_velocity_and_laps():
    cfg = central_config()
    assert {f: getattr(cfg, f) for f in FLAGS} == DEFAULT_SIM_FLAGS


class FakeWebController:
    """ A threaded part in place of the web controller. """
    def update(self):
        pass


@pytest.fixture
def no_web_controller(monkeypatch, tmp_path, gym_modules):
    """ The donkey3 gym car with a web controller that opens no port. """
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(
        'donkeycar.parts.web_controller.web.LocalWebController',
        lambda **kw: FakeWebController())


@pytest.mark.parametrize('gyro, vel, lidar',
                         list(itertools.product([False, True], repeat=3)))
def test_donkey3_gym_outputs_match_run_threaded(no_web_controller, gyro,
                                                vel, lidar):
    cfg = sim_cfg(SIM_RECORD_GYROACCEL=gyro, SIM_RECORD_VELOCITY=vel,
                  SIM_RECORD_LIDAR=lidar)
    cfg.DRIVE_LOOP_HZ = 20
    cfg.WEB_CONTROL_PORT = 8887
    cfg.WEB_INIT_MODE = 'user'
    cfg.MAX_LOOPS = 1
    cfg.DATA_PATH = 'data'
    car_file = os.path.join(TEMPLATES_PATH, 'donkey3_gym.yaml')
    assembly = CarBuilder(cfg, car_file, {'no_tub': True}).build()
    entry = next(p for p in assembly.vehicle.parts
                 if p['name'] == 'donkey_gym')
    gym, outputs = entry['part'], entry['outputs']
    gym._step()
    values = values_of(gym.run_threaded(0.1, 0.2))
    assert len(values) == len(outputs)
    expected = {'cam/image_array': RESET_FRAME,
                'pos/pos': SIM_INFO['pos'], 'car/speed': SIM_INFO['speed'],
                'pos/cte': SIM_INFO['cte']}
    if gyro:
        expected.update({'car/gyro': SIM_INFO['gyro'],
                         'car/accel': SIM_INFO['accel']})
    if vel:
        expected['car/vel'] = SIM_INFO['vel']
    if lidar:
        expected['lidar/dist_array'] = SIM_INFO['lidar']
    expected.update(FLAG_OUTPUTS['SIM_RECORD_LAPS'])
    assert dict(zip(outputs, values)) == expected
    assert assembly.loop == {'rate_hz': 20, 'max_loop_count': 1}


def test_donkey3_gym_passes_the_conf_and_leaves_the_config_unchanged(
        no_web_controller, monkeypatch):
    made = []
    monkeypatch.setattr(
        sys.modules['gymnasium'], 'make',
        lambda name, conf=None: made.append(conf) or FakeEnv())
    package_logger = logging.getLogger('donkeycar')
    monkeypatch.setattr(package_logger, 'level', GYM_LOG_LEVEL)
    gym_conf = dict(GYM_CONF_SETTINGS)
    cfg = sim_cfg(GYM_CONF=gym_conf)
    cfg.DRIVE_LOOP_HZ = 20
    cfg.WEB_CONTROL_PORT = 8887
    cfg.WEB_INIT_MODE = 'user'
    cfg.MAX_LOOPS = 1
    cfg.DATA_PATH = 'data'
    car_file = os.path.join(TEMPLATES_PATH, 'donkey3_gym.yaml')
    CarBuilder(cfg, car_file, {'no_tub': True}).build()
    assert made == [dict(
        GYM_CONF_SETTINGS, log_level=GYM_LOG_LEVEL, exe_path='remote',
        host=SIM_HOST, port=SIM_PORT, guid=0)]
    assert cfg.GYM_CONF == GYM_CONF_SETTINGS
    assert gym_conf == GYM_CONF_SETTINGS


#
# TRAPEZE_EDGE
#
def default_cfg():
    return central_config()


def pattern_image(hw):
    h, w = hw
    # every pixel non-zero and different, so a mask changes exactly the
    # masked pixels
    return (np.arange(h * w * 3).reshape(h, w, 3) % 250 + 1).astype(np.uint8)


def test_trapeze_edge_equals_trapeze_with_defaults():
    cfg = default_cfg()
    img = pattern_image(DEFAULT_HW)
    edge = image_transformer('TRAPEZE_EDGE', cfg).run(img)
    trapeze = image_transformer('TRAPEZE', cfg).run(img)
    assert edge.shape == trapeze.shape == img.shape
    assert np.array_equal(edge, trapeze)
    assert not np.array_equal(edge, img)  # the mask does remove pixels


def test_trapeze_edge_on_larger_image_keeps_configured_edges():
    cfg = default_cfg()
    h, w = LARGE_HW
    img = pattern_image(LARGE_HW)
    out = image_transformer('TRAPEZE_EDGE', cfg).run(img)
    top = cfg.ROI_TRAPEZE_EDGE_TOP
    ul = cfg.ROI_TRAPEZE_EDGE_UL
    ur = cfg.ROI_TRAPEZE_EDGE_UR
    # everything above TOP is masked, the row at TOP starts at UL / ends
    # at width - UR
    assert (out[:top] == 0).all()
    assert (out[top, :ul] == 0).all()
    assert np.array_equal(out[top, ul:w - ur + 1], img[top, ul:w - ur + 1])
    assert (out[top, w - ur + 1:] == 0).all()
    # LL = LR = BOTTOM = 0: the bottom row keeps the full width
    assert np.array_equal(out[h - 1], img[h - 1])
    # image centre is inside the trapezoid
    assert np.array_equal(out[h // 2 + top // 2, w // 2],
                          img[h // 2 + top // 2, w // 2])


def test_trapeze_edge_uses_the_edge_config_keys():
    cfg = default_cfg()
    cfg.ROI_TRAPEZE_EDGE_UL, cfg.ROI_TRAPEZE_EDGE_UR = 5, 6
    cfg.ROI_TRAPEZE_EDGE_LL, cfg.ROI_TRAPEZE_EDGE_LR = 1, 2
    cfg.ROI_TRAPEZE_EDGE_TOP, cfg.ROI_TRAPEZE_EDGE_BOTTOM = 3, 4
    mask = image_transformer('TRAPEZE_EDGE', cfg)
    assert isinstance(mask, cv_parts.ImgTrapezoidalEdgeMask)
    assert (mask.upper_left, mask.upper_right) == (5, 6)
    assert (mask.lower_left, mask.lower_right) == (1, 2)
    assert (mask.top, mask.bottom) == (3, 4)


#
# IMU address
#
def imu_cfg(sensor, address):
    return central_config(HAVE_IMU=True, IMU_SENSOR=sensor,
                          IMU_ADDRESS=address, IMU_DLP_CONFIG=0)


def build_imu(tmp_path, cfg):
    """ The part entries of common/imu.yaml for the config. """
    return build_parts(include_car(tmp_path, 'common/imu.yaml'), cfg)


@pytest.mark.parametrize('address, expected', [
    (None, DEFAULT_ADDR_BNO08X), (CUSTOM_ADDR, CUSTOM_ADDR)])
def test_imu_bno08x_address(imu_module, tmp_path, address,  # noqa: F811
                            expected):
    parts = build_imu(tmp_path, imu_cfg('bno08x', address))
    imu = parts[0]['part']
    assert type(imu).__name__ == 'Bno08xIMU'
    assert imu.sensor.address == expected
    assert parts[0]['outputs'] == ['imu/accel', 'imu/gyro', 'imu/quat']


@pytest.mark.parametrize('address, expected', [
    (None, DEFAULT_ADDR_MPU), (CUSTOM_ADDR, CUSTOM_ADDR)])
def test_imu_mpu6050_address(imu_module, tmp_path, address,  # noqa: F811
                             expected):
    parts = build_imu(tmp_path, imu_cfg('mpu6050', address))
    imu = parts[0]['part']
    assert type(imu).__name__ == 'IMU'
    assert imu.sensor.address == expected
    assert parts[0]['outputs'] == ['imu/accel', 'imu/gyro', 'imu/temp']


@pytest.mark.parametrize('address, expected', [
    (None, DEFAULT_ADDR_MPU), (CUSTOM_ADDR, CUSTOM_ADDR)])
def test_imu_mpu9250_address(imu_module, tmp_path, address,  # noqa: F811
                             expected):
    imu = build_imu(tmp_path, imu_cfg('mpu9250', address))[0]['part']
    assert imu.sensor.kwargs['address_mpu_master'] == expected


def test_no_imu_without_have_imu(tmp_path):
    cfg = imu_cfg('mpu6050', None)
    cfg.HAVE_IMU = False
    assert build_imu(tmp_path, cfg) == []
