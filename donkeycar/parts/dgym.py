import os
import socket
import time
try:
    import gymnasium as gym
    import gym_donkeycar
except ImportError:
    raise ImportError(
        "You need to install gymnasium and gym-donkeycar to use the "
        "DonkeyGymEnv. Please follow the instructions at "
        "https://docs.donkeycar.com/guide/deep_learning/simulator/")
import logging
from prettytable import PrettyTable
import numpy as np
from numpy.linalg import norm

logger = logging.getLogger(__name__)

SIM_HOST = '127.0.0.1'
SIM_PORT = 9091
# the loop rate the simulator needs
SIM_LOOP_HZ = 20


def is_exe(fpath):
    return os.path.isfile(fpath) and os.access(fpath, os.X_OK)


def is_listening(host, port):
    """ True if a server accepts connections at the host and port. """
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        return sock.connect_ex((host, port)) == 0


def check_sim_path(sim_path):
    """ Raise if a local simulator path is missing or not executable. """
    if sim_path == 'remote':
        return
    if not os.path.exists(sim_path):
        raise Exception("The path you provided for the sim does not exist.")
    if not is_exe(sim_path):
        raise Exception("The path you provided is not an executable.")


class DonkeyGymEnv(object):

    @classmethod
    def at_host(cls, loop_hz=None, hide_cuda=False,
                **arguments) -> 'DonkeyGymEnv':
        """
        A DonkeyGymEnv that starts a new simulator only if none answers at
        the host already.

        :param loop_hz:   the rate of the vehicle loop, if the car needs the
                          simulator rate of SIM_LOOP_HZ; None to not check
        :param hide_cuda: hide the CUDA devices first: the simulator uses
                          CUDA, and a pilot that uses it as well runs out of
                          resources; the cars list the simulator before
                          their pilot, so it is made first
        :param arguments: the arguments of DonkeyGymEnv except new_sim
        :return:          the gym environment
        """
        from donkeycar.utils import hide_cuda_devices
        if loop_hz is not None and loop_hz != SIM_LOOP_HZ:
            raise ValueError(f'Sim needs {SIM_LOOP_HZ}Hz, not {loop_hz}')
        if hide_cuda:
            hide_cuda_devices()
        host = arguments.get('host', SIM_HOST)
        port = arguments.get('port', SIM_PORT)
        return cls(new_sim=not is_listening(host, port), **arguments)

    def __init__(self, sim_path, host=SIM_HOST, port=SIM_PORT,
                 headless=0, env_name="donkey-generated-track-v0",
                 sync="asynchronous", conf=None, record_location=False,
                 record_gyroaccel=False, record_velocity=False,
                 record_lidar=False, record_laps=False, delay=0, new_sim=True,
                 respawn_on_game_over=False):
        """
        :param conf: the settings of the gym environment, like GYM_CONF; the
                     level of the donkeycar logger, which --verbose sets to
                     DEBUG, is added as log_level
        """
        level = logging.getLogger('donkeycar').getEffectiveLevel()
        # a new dictionary: the conf of the config must not change
        conf = dict(conf or {}, log_level=level)
        check_sim_path(sim_path)
        if new_sim or sim_path == 'remote':
            conf.update(exe_path=sim_path, host=host, port=port, guid=0)
        self.env = gym.make(env_name, conf=conf)
        self.frame, _ = self.env.reset()
        self.action = [0.0, 0.0, 0.0]
        self.running = True
        self.info = {'pos': (0., 0., 0.),
                     'speed': 0,
                     'cte': 0,
                     'gyro': (0., 0., 0.),
                     'accel': (0., 0., 0.),
                     'vel': (0., 0., 0.),
                     'lidar': []}
        self.delay = float(delay) / 1000
        self.record_location = record_location
        self.record_gyroaccel = record_gyroaccel
        self.record_velocity = record_velocity
        self.record_lidar = record_lidar
        self.record_laps = record_laps
        self.respawn_on_game_over = respawn_on_game_over
        self.done = False

        self.buffer = []

    def delay_buffer(self, frame, info):
        now = time.time()
        buffer_tuple = (now, frame, info)
        self.buffer.append(buffer_tuple)

        # go through the buffer
        num_to_remove = 0
        for buf in self.buffer:
            if now - buf[0] >= self.delay:
                num_to_remove += 1
                self.frame = buf[1]
            else:
                break

        # clear the buffer
        del self.buffer[:num_to_remove]

    def update(self):
        while self.running:
            self._step()

    def _step(self):
        frame, _, terminated, truncated, self.info = \
            self.env.step(self.action)
        self.done = terminated or truncated
        if self.delay <= 0.0:
            self.frame = frame
            return
        self.delay_buffer(frame, self.info)

    def run_threaded(self, steering, throttle, brake=None):
        if steering is None or throttle is None:
            steering = 0.0
            throttle = 0.0
        if brake is None:
            brake = 0.0

        self.action = [steering, throttle, brake]
        game_over = self.done
        if self.done:
            if self.respawn_on_game_over:
                logger.info('Game Over')
                self.env.reset()
                self.done = False

        # Output Sim-car position and other information if configured
        outputs = [self.frame]
        if self.record_location:
            outputs.append(self.info['pos'])
            outputs += self.info['speed'], self.info['cte']
        if self.record_gyroaccel:
            outputs.append(self.info['gyro'])
            outputs.append(self.info['accel'])
        if self.record_velocity:
            outputs.append(self.info['vel'])
        if self.record_lidar:
            outputs.append(self.info['lidar'])
        if self.record_laps:
            outputs.append(self.info.get('last_lap_time', 0.0))
            outputs.append(self.info.get('lap_count', 0))
            outputs.append(game_over)
        if len(outputs) == 1:
            return self.frame
        else:
            return outputs

    def shutdown(self):
        self.running = False
        time.sleep(0.2)
        self.env.close()


class GymLapTimer:
    def __init__(self):
        self.lap_count = 0
        self.last_lap_time = 0.0
        self.last_lap_distance = 0.0
        self.lap_info = []
        logger.info("Create GymLapTimer")

    def run(self, lap_count, last_lap_time, distance):
        if lap_count != self.lap_count:
            # invalid loops in the sim have lap time = 0.0
            is_valid = last_lap_time > 0.1
            lap_length = distance - self.last_lap_distance
            logger.info(f'Recorded {"in" if not is_valid else ""}valid lap'
                        f' {self.lap_count} in '
                        f'{last_lap_time:.2f}s of length {lap_length:.2f}m')
            # store current values
            self.last_lap_time = last_lap_time
            self.last_lap_distance = distance
            info = dict(lap=self.lap_count, time=last_lap_time,
                        distance=lap_length, valid=is_valid)
            self.lap_info.append(info)
            self.lap_count = lap_count

        return self.lap_count

    def shutdown(self):
        logger.info('All lap times:')
        pt = PrettyTable()
        pt.field_names = ["lap", "time (s)", "distance", "valid"]
        valid_laps = []
        for info in self.lap_info:
            row = [info["lap"], f'{info["time"]: 4.2f}',
                   f'{info["distance"]: 5.3f}', info["valid"]]
            pt.add_row(row)
            if info["valid"]:
                valid_laps.append(info["time"])
        laps_sorted = sorted(valid_laps)
        logger.info('\n' + str(pt))
        logger.info('Three fastest laps: '
                    + ",".join(f"{it:.2f}" for it in laps_sorted[:3]))
        logger.info(f'Mean lap time: {sum(laps_sorted)/len(laps_sorted):.2f}, '
                    f'median lap time: '
                    f'{laps_sorted[int(len(laps_sorted)/2)]:.2f}')

    def to_list(self):
        return self.lap_info


class GymOdometer:
    def __init__(self):
        self.last_coordinate = None
        self.total_distance = 0.0
        logger.info("Create GymLapOdometer")

    def run(self, coordinate):
        if self.last_coordinate is None:
            self.last_coordinate = np.array(coordinate)
        else:
            this_coordinate = np.array(coordinate)
            dist = norm(this_coordinate - self.last_coordinate)
            self.last_coordinate = this_coordinate
            self.total_distance += dist
        return self.total_distance
