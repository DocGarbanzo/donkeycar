# -*- coding: utf-8 -*-
import logging
import random
from simple_pid import PID
from donkeycar.utils import *


logger = logging.getLogger(__name__)


class Lambda:
    """
    Wraps a function into a donkey part.
    """
    def __init__(self, f):
        """
        Accepts the function to use.
        """
        self.f = f

    def run(self, *args, **kwargs):
        return self.f(*args, **kwargs)

    def shutdown(self):
        return


class TriggeredCallback:
    def __init__(self, args, func_cb):
        self.args = args
        self.func_cb = func_cb

    def run(self, trigger):
        if trigger:
            self.func_cb(self.args)

    def shutdown(self):
        return


class DelayedTrigger:
    def __init__(self, delay):
        self.ticks = 0
        self.delay = delay

    def run(self, trigger):
        if self.ticks > 0:
            self.ticks -= 1
            if self.ticks == 0:
                return True

        if trigger:
            self.ticks = self.delay

        return False

    def shutdown(self):
        pass


class PIDController:
    """ Performs a PID computation and returns a control value.
        This is based on the elapsed time (dt) and the current value of the
        process variable (i.e. the thing we're measuring and trying to change).
        https://github.com/chrisspen/pid_controller/blob/master/pid_controller/pid.py
    """

    def __init__(self, p=0, i=0, d=0, debug=False):

        # initialize gains
        self.Kp = p
        self.Ki = i
        self.Kd = d

        # initialize delta t variables
        self.prev_tm = time.time()
        self.prev_err = 0
        self.totalError = 0

        # debug flag (set to True for console output)
        self.debug = debug
        self.last_alpha = 0.0

    def run(self, setpoint, feedback):
        # Error and time calculation
        err = feedback - setpoint
        curr_tm = time.time()
        # Calculate time differential.
        dt = curr_tm - self.prev_tm
        # error differential
        dif_error = err - self.prev_err
        # integral error
        self.totalError += err

        # Initialize output variable.
        curr_alpha = 0.0
        # Add proportional component.
        curr_alpha += -self.Kp * err
        # Add integral component.
        curr_alpha += -self.Ki * self.totalError * dt

        # Add differential component (avoiding divide-by-zero).
        if dt > 0:
            curr_alpha += self.Kd * dif_error / float(dt)

        # Maintain memory for next loop.
        self.prev_tm = curr_tm
        self.prev_err = err

        if self.debug:
            print('PID error={0:4.3f} total_error={1:4.3f} dif_error={2:4.3f} '
                  'output={3:4.3f}'
                  .format(err, self.totalError, dif_error, curr_alpha))

        self.last_alpha = curr_alpha
        return curr_alpha

    def shutdown(self):
        pass


class SimplePidController:
    """
    Donkey part wrap of SimplePid https://github.com/m-lundberg/simple-pid
    """
    def __init__(self, p, i, d):
        self.pid = PID(Kp=p, Ki=i, Kd=d)
        self.pid.output_limits = (0, 1)
        logger.info(f"Created SimplePid part p: {p}, i:{i}, d:{d}")

    def run(self, set_point, feedback, e_stop=False):
        self.pid.setpoint = set_point
        out = self.pid(feedback)
        if e_stop:
            self.pid.reset()
            out = 0
        logger.debug(f'PID setpoint: {set_point:4.2f} feedback:'
                     f' {feedback:4.2f} e_stop: {e_stop}')
        return out


class ImgBrightnessNormaliser:
    """
    Donkey part to normalise the image brightness, works on the original
    image with 8-bit int values [0, 255]
    """
    def __init__(self, norm=100, proportional=True):
        """
        :param norm: Normalisation factor between 0 (black) and 255 (white)
        """
        self.norm = norm
        self.relative = proportional
        print('Created part', type(self).__name__, 'using',
              'proportional' if proportional else 'absolute pixel shifting')

    def run(self, img_arr):
        """
        Method to adjust the brightness level to given value using PIL
        :param img_arr:     numpy input image array of ints in [0, 255]
        :return:            numpy image array of ints in [0, 255]
        """
        # determine the average brightness
        brightness = self.brightness(img_arr)
        # this number should be between 0 and 255
        assert 0 <= brightness <= 255, \
            'brightness {:2f} is wrong'.format(brightness)
        if self.relative:
            # if brightness is zero we can't scale, so return input
            if brightness == 0:
                return img_arr
            # this is the factor to be applied
            factor = self.norm / brightness
            # convert to float first and adjust
            img_arr = img_arr.astype(np.float32)
            img_arr *= factor
            # clamp to [0, 255]
            np.clip(img_arr, 0, 255, out=img_arr)
            return img_arr.astype(np.uint8)
        else:
            img_arr_out = img_arr + int(self.norm) - brightness
            np.clip(img_arr_out, 0, 255, out=img_arr_out)
            return img_arr_out

    @staticmethod
    def brightness(img_arr):
        # determine number of pixels = h * w * num-channels
        num = 1
        for j in img_arr.shape:
            num *= j
        # determine the average brightness
        brightness = img_arr.sum() / num
        return brightness


class ImuCombinerNormaliser:
    def __init__(self, cfg):
        self.cfg = cfg
        self.accel_factor = 1.0 / cfg.IMU_ACCEL_NORM
        self.gyro_factor = 1.0 / cfg.IMU_GYRO_NORM

    def run(self, accel, gyro):
        combined = clamp_and_norm(accel, self.accel_factor) + \
                   clamp_and_norm(gyro, self.gyro_factor)
        # crop to number of imu degrees to be used in model
        if hasattr(self.cfg, 'IMU_DIM'):
            combined = combined[:self.cfg.IMU_DIM]
        return combined


class ControlSwitch:
    """ Class to switch between user speed or pilot speed """
    def __init__(self, cfg):
        self.throttle_mult = cfg.AI_THROTTLE_MULT
        self.angle_mult = getattr(cfg, 'AI_ANGLE_MULT', self.throttle_mult)
        logger.info(f"Creating ControlSwitch with throttle mult = "
                    f"{self.throttle_mult}, angle mult = {self.angle_mult}")

    def run(self, user_mode, user_speed, pilot_speed, pilot_angle):
        # currently assume 2 modes 0 = user, 1 = pilot
        if user_mode < 1:
            return pilot_angle * self.angle_mult, user_speed
        else:
            return (pilot_angle * self.angle_mult,
                    pilot_speed * self.throttle_mult)


class SteeringSwitch:
    """ Class to switch between user speed or pilot steering """
    def run(self, user_angle, pilot_angle, user_mode):
        return user_angle if user_mode == 0 else pilot_angle


class SpeedRescaler:
    """ Class to rescale normalised [0,1] speed to car speed """
    def __init__(self, cfg):
        self.max_speed = cfg.MAX_SPEED

    def run(self, norm_speed):
        return norm_speed * self.max_speed


class RecordingCondition:
    """ Class to switch recording based on static or dynamic condition """
    def __init__(self, static_condition=None):
        self.condition = static_condition
        logger.info(f"Creating RecordingCondition with static condition: {self.condition}")

    def run(self, dynamic_condition, throttle_val):
        logger.debug(f"RecordingCondition: static={self.condition}, "
                     f"dynamic={dynamic_condition}, throttle={throttle_val}")
        if self.condition is None:
            return dynamic_condition and throttle_val > 0
        else:
            return self.condition and throttle_val > 0


class ChangeDetector:
    """ Class to detect changes in boolean input values """
    def __init__(self):
        self.previous_value = None
        logger.info("ChangeDetector created")

    def run(self, input_value):
        if self.previous_value is None:
            self.previous_value = input_value
            return False
        
        changed = input_value != self.previous_value
        self.previous_value = input_value
        return changed


class Constant:
    """
    Gives the same value on every run, for example a neutral command when
    a controller is lost.  A list or tuple value fills several outputs.
    """
    def __init__(self, value):
        self.value = value

    def run(self, *args):
        return self.value


class PrintClicked:
    """
    Prints '<key> clicked' for each of its inputs that is true, for
    buttons whose memory keys are its inputs.
    """
    def __init__(self, keys):
        """
        :param keys: the memory keys of the inputs, in order
        """
        self.keys = list(keys)

    def run(self, *values):
        clicked = [key for key, value in zip(self.keys, values) if value]
        for key in clicked:
            print(f'{key} clicked')


class PrintValues:
    """
    Prints its inputs on one line as 'name=value', each value signed with
    four decimals and a missing value as 0.0, for example the channels of
    an RC receiver while they are calibrated.
    """
    def __init__(self, names):
        """
        :param names: the name printed for each input, in order
        """
        self.names = list(names)

    def run(self, *values):
        print(', '.join(f'{name}={value or 0.0:+5.4f}'
                        for name, value in zip(self.names, values)))


class Vectorizer:
    """ Joins the accelerometer and gyroscope vectors into one list. """
    def run(self, accel, gyro):
        """
        :param accel: (ax, ay, az)
        :param gyro:  (gx, gy, gz)
        :return:      [ax, ay, az, gx, gy, gz]
        """
        return list(accel) + list(gyro)


class Combiner:
    """
    True if the signal is on while the user drives (mode 0).  Used to wipe
    records when the user switches back from the pilot because it made a
    mistake.
    """
    def run(self, signal, mode):
        return signal and mode == 0


class SliderSorter:
    """
    The lap percentages of the web controller sliders, sorted by slider
    name.  Until the sliders send values it returns the start values.
    """
    def __init__(self, lap_pct):
        """
        :param lap_pct: the lap percentages before the sliders send values
        """
        self.lap_pct = lap_pct

    def run(self, sliders):
        if not sliders:
            return self.lap_pct
        new_lap_pct = list(dict(sorted(sliders.items())).values())
        if new_lap_pct != self.lap_pct:
            logger.info(f'Updating lap_pct {new_lap_pct}')
        self.lap_pct = new_lap_pct
        return self.lap_pct


class LatchedModeToggle:
    """
    Toggles the mode between 0 and 1 each time its input is true, for a
    latching RC switch whose changes a ChangeDetector reports.
    """
    def __init__(self):
        self.mode = 0
        logger.info('LatchedModeToggle initialized')

    def run(self, changed):
        if not changed:
            return self.mode
        self.mode = 1 - self.mode
        logger.info(f'Mode toggled to {self.mode}')
        return self.mode


class LapPct:
    """
    Random lap percentages for driving a lap pilot in the simulator: every
    40 loops the first value is -1 and the other two are random in [0, 1).
    """
    def __init__(self, lap_pct):
        """
        :param lap_pct: the lap percentages of the first 40 loops, a list of
                        three values
        """
        assert isinstance(lap_pct, list) and len(lap_pct) == 3, \
            "Lap pct must be list of len 3"
        self.count = 0
        self.lap = 0
        self.lap_pct = lap_pct
        logger.info(f"Creating part LapPct: {self.lap_pct}")

    def run(self, lap, game_over=None):
        if self.count % 40 == 0:
            self._draw(lap)
        self.count += 1
        return self.lap_pct

    def _draw(self, lap):
        """ New random lap percentages, at the given lap. """
        self.lap_pct = [-1, random.random(), random.random()]
        self.lap = lap
        logger.info(f"Setting lap pct to {self.lap_pct}")


class OnOff:
    """
    A test signal for the status LED: the mode switches between 0 and 1
    every 400 loops, a lap is signalled every 240 loops and a wipe every
    280 loops.
    """
    def __init__(self):
        self.count = 1
        self.mode = 0

    def run(self):
        if self.count % 400 == 0:
            self.mode = 1 - self.mode
        is_lap = self.count % 240 == 0
        is_wipe = self.count % 280 == 0
        self.count += 1
        return self.mode, is_lap, is_wipe


class Length:
    """ Gives the number of items of its input, 0 for None. """
    def run(self, items):
        return 0 if items is None else len(items)


class RealsensePosToXY:
    """
    Turns the position of an Intel Realsense T265, whose y axis points up,
    x right and z backwards, into the top-down pose coordinates where east
    is positive x and north is positive y.
    """
    def run(self, pos):
        return -pos.z, -pos.x
