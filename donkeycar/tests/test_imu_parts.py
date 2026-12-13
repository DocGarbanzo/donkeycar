"""
Tests for IMU and Bno08xIMU in donkeycar.parts.imu. All hardware libraries
are replaced by fakes in sys.modules, so these run without any hardware.
"""
import importlib
import logging
import sys
import types

import pytest

# Fake sensor readings, one distinct value per field so a swapped index or
# axis order is detected.
MPU6050_ACCEL = {'x': 1.0, 'y': 2.0, 'z': 3.0}
MPU6050_GYRO = {'x': 4.0, 'y': 5.0, 'z': 6.0}
MPU6050_TEMP = 21.5
# Fake gravity constant of the mpu9250_jmdev registers module.
FAKE_GRAVITY = 10.0
# MPU9250 getAllData() has 17 values: [0] unused, 1-3 accel (in g),
# 4-6 gyro, 7-12 not used by IMU, 13-15 mag, 16 temperature.
MPU9250_DATA = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0,
                7.0, 8.0, 9.0, 10.0, 11.0, 12.0,
                13.0, 14.0, 15.0, 16.0]
# BNO08x readings; quaternion is (qi, qj, qk, qr).
BNO_ACCEL = (0.1, 0.5, 9.8)
BNO_GYRO = (0.01, 0.02, 0.03)
BNO_QUAT = (0.0, 0.0, 0.0, 1.0)
# Polls performed before the test calls shutdown() inside poll().
POLLS_BEFORE_SHUTDOWN = 3
# Module names that donkeycar.parts.imu needs at import or construction.
HW_MODULES = ['board', 'busio', 'adafruit_mpu6050', 'adafruit_bno055',
              'adafruit_bno08x', 'adafruit_bno08x.i2c', 'mpu6050',
              'mpu9250_jmdev', 'mpu9250_jmdev.registers',
              'mpu9250_jmdev.mpu_9250']


class FakeMpu6050:
    fail = False

    def __init__(self, addr):
        self.address = addr

    def get_all_data(self):
        if FakeMpu6050.fail:
            raise OSError('i2c read failed')
        return [dict(MPU6050_ACCEL), dict(MPU6050_GYRO), MPU6050_TEMP]


class FakeMpu9250:
    fail = False

    def __init__(self, **kwargs):
        self.kwargs = kwargs

    def calibrateMPU6500(self):
        pass

    def configure(self):
        pass

    def getAllData(self):
        if FakeMpu9250.fail:
            raise OSError('i2c read failed')
        return list(MPU9250_DATA)


class FakeBno:
    """Stands in for BNO08X_I2C; attributes are read like properties."""
    def __init__(self, i2c, address):
        self.address = address
        self.features = []
        self.acceleration = BNO_ACCEL
        self.gyro = BNO_GYRO
        self.quaternion = BNO_QUAT

    def enable_feature(self, feature):
        self.features.append(feature)


def _module(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    return mod


@pytest.fixture
def imu_module(monkeypatch):
    FakeMpu6050.fail = False
    FakeMpu9250.fail = False
    fakes = {
        'board': _module('board', SCL=1, SDA=2),
        'busio': _module('busio', I2C=lambda scl, sda: object()),
        'adafruit_mpu6050': _module('adafruit_mpu6050'),
        'adafruit_bno055': _module('adafruit_bno055'),
        'adafruit_bno08x': _module(
            'adafruit_bno08x', BNO_REPORT_ACCELEROMETER='acc',
            BNO_REPORT_GYROSCOPE='gyro', BNO_REPORT_ROTATION_VECTOR='rot'),
        'adafruit_bno08x.i2c': _module('adafruit_bno08x.i2c',
                                       BNO08X_I2C=FakeBno),
        'mpu6050': _module('mpu6050', mpu6050=FakeMpu6050),
        'mpu9250_jmdev': _module('mpu9250_jmdev'),
        'mpu9250_jmdev.registers': _module(
            'mpu9250_jmdev.registers', AK8963_ADDRESS=0, GFS_1000=0,
            AFS_4G=0, AK8963_BIT_16=0, AK8963_MODE_C100HZ=0,
            GRAVITY=FAKE_GRAVITY),
        'mpu9250_jmdev.mpu_9250': _module('mpu9250_jmdev.mpu_9250',
                                          MPU9250=FakeMpu9250),
    }
    for name, mod in fakes.items():
        monkeypatch.setitem(sys.modules, name, mod)
    monkeypatch.delitem(sys.modules, 'donkeycar.parts.imu', raising=False)
    return importlib.import_module('donkeycar.parts.imu')


ZERO3 = (0., 0., 0.)


@pytest.mark.parametrize('sensor', ['mpu6050', 'mpu9250'])
def test_run_threaded_before_poll_returns_zeros(imu_module, sensor):
    imu = imu_module.IMU(sensor=sensor)
    assert imu.run_threaded() == (ZERO3, ZERO3, 0.)


def test_mpu6050_poll_converts_dicts_to_tuples_in_xyz_order(imu_module):
    imu = imu_module.IMU(sensor='mpu6050')
    imu.poll()
    accel, gyro, temp = imu.run_threaded()
    assert accel == (1.0, 2.0, 3.0)
    assert gyro == (4.0, 5.0, 6.0)
    assert temp == MPU6050_TEMP
    assert isinstance(accel, tuple) and isinstance(gyro, tuple)


def test_mpu9250_poll_scales_accel_by_gravity(imu_module):
    imu = imu_module.IMU(sensor='mpu9250')
    imu.poll()
    accel, gyro, temp = imu.run_threaded()
    assert accel == (1.0 * FAKE_GRAVITY, 2.0 * FAKE_GRAVITY,
                     3.0 * FAKE_GRAVITY)
    assert gyro == (4.0, 5.0, 6.0)
    assert temp == 16.0
    assert isinstance(accel, tuple) and isinstance(gyro, tuple)


@pytest.mark.parametrize('sensor, fake',
                         [('mpu6050', FakeMpu6050), ('mpu9250', FakeMpu9250)])
def test_failed_read_is_logged_and_keeps_last_values(
        imu_module, sensor, fake, caplog):
    imu = imu_module.IMU(sensor=sensor)
    imu.poll()
    before = imu.run_threaded()
    fake.fail = True
    with caplog.at_level(logging.ERROR, logger=imu_module.logger.name):
        imu.poll()
    assert 'Failed to read IMU' in caplog.text
    assert 'i2c read failed' in caplog.text
    assert imu.run_threaded() == before


def test_run_polls_and_returns(imu_module):
    imu = imu_module.IMU(sensor='mpu6050')
    assert imu.run() == ((1.0, 2.0, 3.0), (4.0, 5.0, 6.0), MPU6050_TEMP)


def test_bno08x_run_threaded_returns_sensor_values(imu_module):
    imu = imu_module.Bno08xIMU()
    assert imu.run_threaded() == (ZERO3, ZERO3, (0., 0., 0., 0.))
    imu.poll()
    assert imu.run_threaded() == (BNO_ACCEL, BNO_GYRO, BNO_QUAT)
    assert imu.sensor.features == ['acc', 'gyro', 'rot']


def test_bno08x_failed_read_is_logged(imu_module, caplog):
    imu = imu_module.Bno08xIMU()
    imu.poll()
    imu.sensor.quaternion = None  # tuple(None) raises TypeError
    with caplog.at_level(logging.ERROR, logger=imu_module.logger.name):
        imu.poll()
    assert 'Failed to read BNO08x' in caplog.text


def test_bno08x_output_feeds_ekf_fusion(imu_module):
    from donkeycar.parts.gps_imu_fusion import EKFFusion
    imu = imu_module.Bno08xIMU()
    fusion = EKFFusion()
    gps = (100.0, 200.0)
    accel, gyro, quat = imu.run()
    # first call initializes the filter from GPS and the identity quaternion
    assert fusion.run(gps, accel, gyro, quat) == (100.0, 200.0, 0.0)
    # standing still on the same GPS fix: position stays put, yaw is 0
    x, y, yaw = fusion.run(gps, *imu.run())
    assert (x, y, yaw) == pytest.approx((100.0, 200.0, 0.0), abs=1.0)
    assert yaw == 0.0


@pytest.mark.parametrize('cls_name', ['IMU', 'Bno08xIMU'])
def test_shutdown_stops_update(imu_module, monkeypatch, cls_name):
    imu = getattr(imu_module, cls_name)()
    polls = []

    def fake_poll():
        polls.append(1)
        if len(polls) == POLLS_BEFORE_SHUTDOWN:
            imu.shutdown()

    monkeypatch.setattr(imu, 'poll', fake_poll)
    monkeypatch.setattr(imu_module.time, 'sleep', lambda s: None)
    imu.update()  # returns only because shutdown() cleared the flag
    assert imu.on is False
    assert len(polls) == POLLS_BEFORE_SHUTDOWN


def test_imu_classes_share_polled_base(imu_module):
    assert issubclass(imu_module.IMU, imu_module.PolledImu)
    assert issubclass(imu_module.Bno08xIMU, imu_module.PolledImu)
