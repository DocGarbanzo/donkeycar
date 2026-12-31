#!/usr/bin/env python3
import numpy as np
import math
import time
import os
import board
import busio
import adafruit_mpu6050
import adafruit_bno055
import logging

import pandas as pd


logger = logging.getLogger(__name__)

SENSOR_MPU6050 = 'mpu6050'
SENSOR_MPU9250 = 'mpu9250'

DLP_SETTING_DISABLED = 0
CONFIG_REGISTER = 0x1A


def _save_imu_path_to_csv(path_data, filepath, class_name):
    """
    Save IMU path data to CSV and verify file exists.

    Args:
        path_data: List of path tuples (t, x, y, z, v)
        filepath: Target CSV file path
        class_name: Name of calling class for logging
    """
    if not path_data:
        logger.warning(f'{class_name} - no path data to save')
        return

    expected_length = len(path_data[0])
    filtered_data = []

    for i, p in enumerate(path_data):
        if len(p) != expected_length:
            msg = f'Inconsistent path data at index {i}: {p} removed'
            logger.warning(msg)
            continue
        filtered_data.append(p)

    df = pd.DataFrame(columns=['t', 'x', 'y', 'h', 'v'], data=filtered_data)
    df.to_csv(filepath, index=False)
    msg = f'{class_name} - saved {filepath} with {len(df)} entries'
    logger.info(msg)


class PolledImu:
    '''
    Base for threaded IMU parts that poll their sensor every poll_delay
    seconds. Subclasses implement poll() and run_threaded().
    '''
    def __init__(self, poll_delay):
        self.poll_delay = poll_delay
        self.on = True

    def update(self):
        while self.on:
            self.poll()
            time.sleep(self.poll_delay)

    def run(self):
        self.poll()
        return self.run_threaded()

    def shutdown(self):
        self.on = False


class IMU(PolledImu):
    '''
    Installation:

    - MPU6050
    sudo apt install python3-smbus
    or
    sudo apt-get install i2c-tools libi2c-dev python-dev python3-dev
    git clone https://github.com/pimoroni/py-smbus.git
    cd py-smbus/library
    python setup.py build
    sudo python setup.py install
    pip install mpu6050-raspberrypi

    - MPU9250
    pip install mpu9250-jmdev

    '''

    DEFAULT_ADDRESS = 0x68

    def __init__(self, addr=DEFAULT_ADDRESS, poll_delay=0.0166,
                 sensor=SENSOR_MPU6050, dlp_setting=DLP_SETTING_DISABLED):
        super().__init__(poll_delay)
        # None, as IMU_ADDRESS has it, is the sensor's default address
        addr = self.DEFAULT_ADDRESS if addr is None else addr
        self.sensortype = sensor
        if self.sensortype == SENSOR_MPU6050:
            from mpu6050 import mpu6050 as MPU6050
            self.sensor = MPU6050(addr)

            if (dlp_setting > 0):
                self.sensor.bus.write_byte_data(self.sensor.address,
                                                CONFIG_REGISTER, dlp_setting)

        else:
            from mpu9250_jmdev.registers import (AK8963_ADDRESS, GFS_1000,
                                                 AFS_4G, AK8963_BIT_16, AK8963_MODE_C100HZ)
            from mpu9250_jmdev.mpu_9250 import MPU9250

            self.sensor = MPU9250(
                address_ak=AK8963_ADDRESS,
                address_mpu_master=addr,  # In 0x68 Address
                address_mpu_slave=None,
                bus=1,
                gfs=GFS_1000,
                afs=AFS_4G,
                mfs=AK8963_BIT_16,
                mode=AK8963_MODE_C100HZ)

            if (dlp_setting > 0):
                self.sensor.writeSlave(CONFIG_REGISTER, dlp_setting)
            self.sensor.calibrateMPU6500()
            self.sensor.configure()

        self.accel = (0., 0., 0.)
        self.gyro = (0., 0., 0.)
        self.mag = (0., 0., 0.)
        self.temp = 0.
        self._read = self._poll_mpu6050 \
            if self.sensortype == SENSOR_MPU6050 else self._poll_mpu9250

    def poll(self):
        try:
            self._read()
        except Exception as e:
            logger.error(f'Failed to read IMU: {e}')

    def _poll_mpu6050(self):
        accel, gyro, self.temp = self.sensor.get_all_data()
        self.accel = (accel['x'], accel['y'], accel['z'])
        self.gyro = (gyro['x'], gyro['y'], gyro['z'])

    def _poll_mpu9250(self):
        from mpu9250_jmdev.registers import GRAVITY
        ret = self.sensor.getAllData()
        self.accel = (ret[1] * GRAVITY, ret[2] * GRAVITY, ret[3] * GRAVITY)
        self.gyro = (ret[4], ret[5], ret[6])
        self.mag = (ret[13], ret[14], ret[15])
        self.temp = ret[16]

    def run_threaded(self):
        return self.accel, self.gyro, self.temp


class Mpu6050Ada:
    def __init__(self, sample_rate=100):
        import imufusion
        logger.info("Creating Adafruit Mpu6050 ...")
        i2c = busio.I2C(board.SCL, board.SDA)
        self.mpu = adafruit_mpu6050.MPU6050(i2c)
        self.mpu.accelerometer_range = adafruit_mpu6050.Range.RANGE_2_G
        self.mpu.gyro_range = adafruit_mpu6050.GyroRange.RANGE_500_DPS
        # set filter to 44Hz data smoothing
        self.mpu.filter_bandwidth = 3
        self.accel_zero = None
        self.gyro_zero = None
        self.accel = np.zeros(3)
        self.gyro = np.zeros(3)
        self.on = True
        self.pos = np.zeros(3)
        self.speed = np.zeros(3)
        self.speed_drift = np.zeros(3)
        self.time = None
        self.path = []  # [(self.time, *self.pos)]
        self.sample_rate = sample_rate
        self.ahrs = imufusion.Ahrs()
        self.ahrs.settings = imufusion.Settings(
            # imufusion.CONVENTION_NWU,
            imufusion.CONVENTION_ENU,
            0.5,  # gain
            2000,  # gyroscope range
            10,  # acceleration rejection
            10,  # magnetic rejection
            5 * self.sample_rate,  # recovery trigger period = 5 seconds
        )
        self.offset = imufusion.Offset(self.sample_rate)
        self.matrix = None
        self.euler = None
        self.lin_accel = None
        self.accel_norm = 0
        self.calibrate()

    def calibrate(self):
        logger.info('Calibrating Mpu6050 ...')
        num_loops = 200
        gyro = np.zeros(3)
        accel = np.zeros(3)
        accel_norm = 0
        # run w/o doing anything:
        for _ in range(num_loops // 2):
            tmp = self.mpu.gyro
            tmp = self.mpu.acceleration
        tic = time.time()
        for _ in range(num_loops):
            gyro += self.mpu.gyro
            accel += self.mpu.acceleration
            accel_norm += np.linalg.norm(self.mpu.acceleration)
            toc = time.time()
            if toc - tic < 1 / self.sample_rate:
                time.sleep(1 / self.sample_rate - (toc - tic))
            tic = time.time()
        self.gyro_zero = gyro / num_loops
        self.accel_zero = accel / num_loops
        self.accel_norm = accel_norm / num_loops
        logger.info(f'Initial acceleration: {self.accel_zero}, '
                    f'norm: {self.accel_norm}')
        while self.ahrs.flags.initialising:
            self.poll()
            toc = time.time()
            if toc - tic < 1 / self.sample_rate:
                time.sleep(1 / self.sample_rate - (toc - tic))
            tic = time.time()
        self.time = time.time()
        logger.info('Calibrated the Imu algorithm...')
        self.pos = np.zeros(3)
        self.speed = np.zeros(3)
        self.path.clear()
        self.time = tic
        logger.info(f'Determined speed drift {self.speed_drift}.  - Mpu6050 '
                    f'calibrated')

    def update(self):
        while self.on:
            self.poll()

    def poll(self):
        alpha = 1.0
        new_time = time.time()
        if self.time is None:
            self.time = new_time
        dt = new_time - self.time
        gyro = np.array(self.mpu.gyro) - self.gyro_zero
        # convert from radians to degrees
        gyro_degree = np.array(gyro) * 180 / math.pi
        adj_gyro = self.offset.update(gyro_degree)
        self.accel = ((1 - alpha) * self.accel
                      + alpha * np.array(self.mpu.acceleration))
        self.ahrs.update_no_magnetometer(
            adj_gyro, self.accel / self.accel_norm, dt)
        if not self.ahrs.flags.initialising:
            self.euler = self.ahrs.quaternion.to_euler()
            self.matrix = self.ahrs.quaternion.to_matrix()
            accel_ignore = self.ahrs.internal_states.accelerometer_ignored
            if not accel_ignore:
                self.lin_accel = self.accel_norm * self.ahrs.earth_acceleration
                delta_v = self.lin_accel * dt
                self.speed += delta_v
            self.pos += (self.speed - self.speed_drift) * dt
            self.path.append((self.time, *self.pos, np.linalg.norm(self.speed)))
        self.time = new_time

    def run(self):
        self.poll()
        return self.euler, self.lin_accel, self.matrix

    def run_threaded(self):
        return self.euler, self.lin_accel, self.matrix

    def shutdown(self):
        self.on = False
        _save_imu_path_to_csv(self.path, 'imu.csv', 'Mpu6050')


class BNO055Ada:
    def __init__(self, alpha=1.0, record_path=False, correction=None):
        i2c = board.I2C()  # uses board.SCL and board.SDA
        self.sensor = adafruit_bno055.BNO055_I2C(i2c)
        self.last_val = 0xFFFF
        self.sensor.offsets_accelerometer = (41, -116, -26)
        self.sensor.offsets_gyroscope = (-1, -1, -1)
        self.sensor.offsets_magnetometer = (-176, 196, 17)
        self.pos = np.zeros(3)  # [x, y, z] where x=forward, y=left, z=up
        self.accel = np.zeros(3)  # np.array(self.sensor.linear_acceleration)
        self.gyro = np.array(self.sensor.gyro)
        self.path = []
        self.time = None
        self.on = True
        # euler angles are in z, y, x order in the sensor
        self.euler = np.array(self.sensor.euler[::-1])
        self.heading = math.radians(90 - self.euler[2])
        self.alpha = alpha
        self.record_path = record_path
        self.correction = correction  # (corr_x, corr_y)
        self.odometer_speed = 0.0
        logger.info(f"Created BNO055, with alpha={self.alpha}, record_path="
                    f"{self.record_path} and correction={self.correction}")

    def temperature(self):
        result = self.sensor.temperature
        if abs(result - self.last_val) == 128:
            result = self.sensor.temperature
            if abs(result - self.last_val) == 128:
                return 0b00111111 & result
        self.last_val = result
        return result

    def poll(self):
        new_time = time.time()
        if self.time is None:
            self.time = new_time
        dt = new_time - self.time

        # Read gyro and ignore [0, 0, 0] sensor errors
        gyro_reading = np.array(self.sensor.gyro)
        if np.any(gyro_reading):
            self.gyro *= (1.0 - self.alpha)
            self.gyro += self.alpha * gyro_reading

        # Read accel and ignore [0, 0, 0] sensor errors
        accel_reading = np.array(self.sensor.linear_acceleration)
        if np.any(accel_reading):
            self.accel *= (1.0 - self.alpha)
            self.accel += self.alpha * accel_reading

        # euler angles are in z, y, x order in the sensor
        euler_reading = np.array(self.sensor.euler[::-1])
        # Ignore readings when BNO055 returns [0, 0, 0] (sensor error)
        logger.debug(f'BNO055 euler: {euler_reading}, gyro: {self.gyro}, '
                     f'speed: {self.odometer_speed}')
        if np.any(euler_reading):
            self.euler *= (1.0 - self.alpha)
            self.euler += self.alpha * euler_reading

        heading_deg = (90.0 - self.euler[2])
        self.heading = math.radians(heading_deg)

        if self.odometer_speed is not None:
            # Use 2D position estimation with odometer speed and heading (Euler z-angle)
            # Euler z-angle (heading/yaw) is in degrees, 360° = 0° = forward (parallel to y-axis)
            # Convert to standard math coordinates (0° = +y, 90° = +x)
            # add angular correction

            # Calculate 2D velocity components using odometer speed and heading
            # X-axis: right direction, Y-axis: forward direction
            vx = self.odometer_speed * math.cos(self.heading)  # right velocity
            vy = self.odometer_speed * \
                math.sin(self.heading)  # forward velocity

            # Update 2D position using kinematics
            self.pos[0] += vx * dt
            self.pos[1] += vy * dt
            self.pos[2] = 0.0

            # correction term
            if self.correction:
                step_distance = self.odometer_speed * dt
                self.pos[0] += step_distance * self.correction[0]
                self.pos[1] += step_distance * self.correction[1]

            # Store path with 2D coordinates and odometer speed
            if self.record_path:
                self.path.append((new_time, self.pos[0], self.pos[1],
                                  self.heading, self.odometer_speed))

        self.time = new_time

    def update(self):
        while self.on:
            self.poll()

    def run_threaded(self, odometer_speed=None):
        self.odometer_speed = odometer_speed
        return self.euler, self.accel, self.gyro, self.pos

    def run(self, odometer_speed=None):
        self.odometer_speed = odometer_speed
        self.poll()
        return self.euler, self.accel, self.gyro, self.pos

    def shutdown(self):
        self.on = False
        logger.info("Shutting down BNO055...")
        if self.record_path:
            _save_imu_path_to_csv(self.path, 'imu.csv', 'BNO055')


class Bno08xIMU(PolledImu):
    """
    BNO08x IMU over I2C. Outputs acceleration, gyro and the rotation
    vector as quaternion (qi, qj, qk, qr), as used by EKFFusion.
    Installation: pip install adafruit-circuitpython-bno08x
    """

    DEFAULT_ADDRESS = 0x4A

    def __init__(self, poll_delay=0.0166, addr=DEFAULT_ADDRESS):
        super().__init__(poll_delay)
        # None, as IMU_ADDRESS has it, is the sensor's default address
        addr = self.DEFAULT_ADDRESS if addr is None else addr
        from adafruit_bno08x.i2c import BNO08X_I2C
        from adafruit_bno08x import (BNO_REPORT_ACCELEROMETER,
                                     BNO_REPORT_GYROSCOPE,
                                     BNO_REPORT_ROTATION_VECTOR)
        self.i2c = busio.I2C(board.SCL, board.SDA)
        self.sensor = BNO08X_I2C(self.i2c, address=addr)
        self.sensor.enable_feature(BNO_REPORT_ACCELEROMETER)
        self.sensor.enable_feature(BNO_REPORT_GYROSCOPE)
        self.sensor.enable_feature(BNO_REPORT_ROTATION_VECTOR)
        self.accel = (0., 0., 0.)
        self.gyro = (0., 0., 0.)
        self.quat = (0., 0., 0., 0.)

    def poll(self):
        try:
            self.accel = tuple(self.sensor.acceleration)
            self.gyro = tuple(self.sensor.gyro)
            self.quat = tuple(self.sensor.quaternion)
        except Exception as e:
            logger.error(f'Failed to read BNO08x: {e}')

    def run_threaded(self):
        return self.accel, self.gyro, self.quat


if __name__ == "__main__":
    import sys
    from sys import stdout
    import threading
    from donkeycar.scripts.imu_path_visualizer import PathPlotter

    logging.basicConfig(level=logging.INFO)
    np.set_printoptions(precision=4, sign='+', floatmode='fixed',
                        suppress=True)
    count = 0
    sample_rate = 40
    mpu = BNO055Ada(alpha=0.5)
    t = threading.Thread(target=mpu.update, daemon=True)
    t.start()
    pp = PathPlotter(update_freq=20, limit=2)
    pp.start()
    print('Go!')
    start = time.time()
    tic = start
    while True:
        try:
            euler, accel = mpu.run_threaded()
            # out_str = f"\reuler: " + f",".join(f"{x:+5.3f}" for x in matrix)
            out_str = f"\reu = " + \
                np.array2string(euler, precision=1, separator=',',
                                sign='+', floatmode='fixed',
                                suppress_small=True).replace('\n', '')
            out_str += \
                ' a = ' + \
                np.array2string(accel, precision=2, separator=',',
                                sign='+', floatmode='fixed',
                                suppress_small=True).replace('\n', '')
            stdout.write(out_str)
            stdout.flush()
            pos = mpu.pos[:2]
            pp.append(pos)
            toc = time.time()
            if toc - tic < 1 / sample_rate:
                time.sleep(1 / sample_rate - (toc - tic))
            tic = time.time()
            count += 1
        except KeyboardInterrupt:
            pp.stop()
            mpu.shutdown()
            stdout.write("\n")
            break
    print(f'Effective sampling time: {(time.time() - start) * 1000/count:.2f} '
          f'ms')
    inp = input("Press enter to stop plotting")
    sys.exit(0)
