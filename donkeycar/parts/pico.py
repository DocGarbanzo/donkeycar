import atexit
import glob
import os
import time
from typing import Union

import serial
import json
import logging
from threading import Lock, Thread

from serial.serialutil import SerialTimeoutException

logger = logging.getLogger(__name__)

READY_TIMEOUT_S = 2.0
instance = None


def detect_pico_port() -> str:
    env_port = os.getenv("DONKEY_PICO_PORT")
    if env_port:
        return env_port
    preferred = ["/dev/ttyACM1", "/dev/ttyACM0"]
    for port in preferred:
        if os.path.exists(port):
            return port
    matches = sorted(glob.glob("/dev/ttyACM*"))
    if matches:
        return matches[0]
    return "/dev/ttyACM1"


class Pico:
    """
    Pi Pico class to communicate with the Pico over usb. We use the same usb
    cable for power and data. The Pico is connected to the computer and can
    handle file copy / repl on /dev/ttyACM0 while doing bidirectional data
    transfer on /dev/ttyACM1.

    To set up the pins on the pico, we need to send a configuration dictionary.
    An example is here:

    pin_configuration = {
        'input_pins': {
            'GP13': dict(mode='INPUT', pull=1),
            'GP18': dict(mode='PULSE_IN', maxlen=8, auto_clear=True),
            'GP17': dict(mode='PULSE_IN_COUNTER', maxlen=64,
                         frequency=20_000),
            'GP19': dict(mode='PWM_IN', duty_center=0.09),
            'GP28': dict(mode='ANALOG_IN'),
        },
        'output_pins': {
            'GP14': dict(mode='OUTPUT'),
            'GP15': dict(mode='PWM', frequency=60, duty_cycle=0.06),
        },
    }

    The dictionary is required to have either 'input_pins' or 'output_pins'
    or both as keys. Input and output refers to the pins on the pico,
    i.e. an input pin reads values and sends those to the pi.

    The values of 'input_pins' and 'output_pins' contain dictionaries with
    the pin GPIO as key and the pin configuration as value. The pin
    configuration is a dictionary with key-values depending on the mode of
    the pin. All pins use the 'mode' key for the pin type. The 'mode' key
    is required for all pins. The different supported modes are:
        'INPUT': for digital input, 'pull' 1 is pull up, 2 pull down
        'PULSE_IN': for pulse input
        'PULSE_IN_COUNTER': for pulse input counted by the PIO
        'PWM_IN': for the duty cycle of a pwm input, like an RC receiver
            channel; 'duty_center' is the duty cycle until a pulse is read
        'ANALOG_IN': for analog input
    The different output modes are:
        'OUTPUT': for digital output
        'PWM': for pulse width modulation output
    See above examples for the required keys for each mode. These keys are
    the ones the firmware pico/circuit/code.py reads in pin_from_dict.
    """

    def __init__(self, port: str | None = None):
        """
        Initialize the Pico communicator.
        :param port: port for data connection
        """
        port = port or detect_pico_port()
        self.serial = serial.Serial(port, 115200)  # , write_timeout=10.0)
        self.counter = 0
        self.running = True
        self.pin_configuration = dict()
        self.send_dict = dict()
        # need to guarantee dictionary order as we might receive the
        # dictionary with a different order of keys after deserialisation
        self.receive_dict = dict()
        self.pulse_in_pins = set()
        self.lock = Lock()
        self.start = None
        logger.info(f"Creating Pico on port: {port}, initialising comms...")
        # send the initial setup dictionary to clear all pins
        pack = json.dumps(dict(input_pins={}, output_pins={})) + "\n"
        try:
            self.serial.write(pack.encode())
            self.t = Thread(target=self.loop, args=(), daemon=True)
            self.t.start()
            atexit.register(self.stop)
        except SerialTimeoutException as e:
            logger.error(f"Failed to initialise Pi Pico dict because of {e}")
            raise RuntimeError("Failed to initialise Pi Pico.")
        except Exception as e:
            logger.error(f"Failed to initialise Pi Pico dict because of {e}")
            raise RuntimeError("Failed to initialise Pi Pico.")
        logger.info(f"...Pico communication initialised.")

    def loop(self):
        """
        Donkey parts interface. We are sending newline delimited json strings
        and expect the same in return.
        """
        # clear the input buffer
        self.serial.reset_input_buffer()
        self.serial.reset_output_buffer()
        self.start = time.time()
        while self.running:
            send_response = True
            pack = None
            try:
                bytes_in = self.serial.read_until()
                str_in = bytes_in.decode()[:-1]
                received_dict = json.loads(str_in)
                with self.lock:
                    self._update_receive_dict(received_dict)
                    pack = json.dumps(self.send_dict) + "\n"
                if self.counter % 10 == 0:
                    logger.debug(f"Last received: {received_dict}")
            except ValueError as e:
                logger.error(
                    f"Failed to load json in loop {self.counter} "
                    f"because of {e}. Expected json, but got: "
                    f"+++{str_in}+++"
                )
            except Exception as e:
                logger.error(
                    f"Problem with serial comms {e} " f"in loop {self.counter}"
                )
                send_response = False
            if send_response and pack is not None:
                try:
                    self.serial.write(pack.encode())
                    if self.counter % 10 == 0:
                        logger.debug(f"Last sent: {self.send_dict}")
                except Exception as e:
                    logger.error(f"Failed to send in loop {self.counter}: {e}")
            self.counter += 1
        logger.info("Pico loop stopped.")

    def _wait_until_ready(self, timeout_s: float = READY_TIMEOUT_S):
        deadline = time.time() + timeout_s
        while self.counter == 0 and self.running:
            if time.time() >= deadline:
                raise RuntimeError("Pico did not become ready in time")
            time.sleep(0.1)
        if self.counter == 0:
            raise RuntimeError("Pico is not running")

    def write(self, gpio: str, value: Union[float, int]) -> None:
        """
        :param gpio:    the gpio pin to write to
        :param value:   the value to write
        """
        self._wait_until_ready()
        with self.lock:
            assert gpio in self.send_dict, f"Pin {gpio} not in send_dict."
            self.send_dict[gpio] = value
        # Yield to loop(); tight callers starve it from acquiring the lock
        time.sleep(0.0001)

    def read(self, gpio):
        """
        :param gpio:    the gpio pin to read from
        :return:        the value of the pin
        """
        self._wait_until_ready()
        with self.lock:
            if gpio not in self.receive_dict:
                msg = (
                    f"Pin {gpio} not in receive_dict. Known pins: "
                    f"{', '.join(self.receive_dict.keys())}"
                )
                logger.error(msg)
                raise RuntimeError(msg)
            return self._read_pin_data(gpio)

    def stop(self):
        if not self.running:
            return
        self.running = False
        time.sleep(0.1)
        try:
            self.serial.reset_input_buffer()
            self.serial.reset_output_buffer()
            self.serial.close()
        except Exception as e:
            logger.warning(f"Error while stopping Pico serial: {e}")
        total_time = 0.0 if self.start is None else time.time() - self.start
        avg_ms = 0.0 if self.counter == 0 else total_time * 1000 / self.counter
        logger.info(
            f"Pico communication disconnected, ran {self.counter} "
            f"loops, each loop taking {avg_ms:5.1f} ms."
        )

    def setup_input_pin(self, gpio: str, mode: str, **kwargs) -> None:
        """
        :param gpio:    the gpio pin to set up
        :param mode:    the mode of the pin
        :param kwargs:  additional arguments for the mode
        """
        assert mode in (
            "INPUT",
            "PULSE_IN",
            "PULSE_IN_COUNTER",
            "ANALOG_IN",
            "PWM_IN",
        ), f"Mode {mode} not supported for input pins."

        setup_dict = dict(input_pins={gpio: dict(mode=mode, **kwargs)})
        logger.info(
            f"Setting up input pin {gpio} in mode {mode} using "
            f"setup dict {setup_dict}"
        )
        try:
            # send the setup dictionary
            pack = json.dumps(setup_dict) + "\n"
            logger.debug(f"Sending setup dict: {pack}")
            logger.debug(f"Reset input buffer.")
            self.serial.reset_input_buffer()
            logger.debug(f"Reset output buffer.")
            self.serial.reset_output_buffer()
            logger.debug(f"Writing setup dict to serial.")
            self.serial.write(pack.encode())
        except Exception as e:
            logger.error(
                f"Input pin {gpio} setup failed to send setup dict "
                f"because of {e}, skipping."
            )
        # Track PULSE_IN pins for special handling
        if mode in ("PULSE_IN", "PULSE_IN_COUNTER"):
            self.pulse_in_pins.add(gpio)
        with self.lock:
            self.receive_dict[gpio] = (
                [] if mode in ("PULSE_IN", "PULSE_IN_COUNTER") else 0
            )

    def setup_output_pin(self, gpio: str, mode: str, **kwargs) -> None:
        """
        :param gpio:    the gpio pin to set up
        :param mode:    the mode of the pin
        :param kwargs:  additional arguments for the mode
        """

        assert mode in (
            "OUTPUT",
            "PWM",
        ), f"Mode {mode} not supported for output pins on Pico"
        setup_dict = dict(output_pins={gpio: dict(mode=mode, **kwargs)})
        logger.info(
            f"Setting up output pin {gpio} in mode {mode} using "
            f"setup dict {setup_dict}"
        )
        try:
            with self.lock:
                # send the setup dictionary
                pack = json.dumps(setup_dict) + "\n"
                self.serial.reset_input_buffer()
                self.serial.reset_output_buffer()
                self.serial.write(pack.encode())
                time.sleep(0.2)
                self.send_dict[gpio] = \
                    0 if mode == "OUTPUT" else kwargs["duty_cycle"]
        except Exception as e:
            logger.error(
                f"Output pin {gpio} setup failed to send setup dict "
                f"because of {e}, skipping."
            )

    def remove_pin(self, gpio: str) -> None:
        """
        :param gpio:    the gpio pin to remove
        """
        logger.info(f"Try removing pin {gpio}")
        try:
            with self.lock:
                setup_dict = dict()
                if gpio in self.receive_dict:
                    setup_dict["input_pins"] = {gpio: {}}
                    del self.receive_dict[gpio]
                    self.pulse_in_pins.discard(gpio)
                    logger.info(f"Removed input pin {gpio} on pico.")
                elif gpio in self.send_dict:
                    setup_dict["output_pins"] = {gpio: {}}
                    del self.send_dict[gpio]
                    logger.info(f"Removed output pin {gpio} on pico.")
                else:
                    logger.warning(f"Pin {gpio} not in send or receive dict.")
                    return
                pack = json.dumps(setup_dict) + "\n"
            # send the setup dictionary
            self.serial.reset_input_buffer()
            self.serial.reset_output_buffer()
            self.serial.write(pack.encode())
        except Exception as e:
            logger.error(
                f"Remove pin {gpio} failed with exception {e}, " f"skipping."
            )

    def _update_receive_dict(self, received_dict: dict) -> None:
        """
        Update receive_dict with new data, handling PULSE_IN pins specially.
        For PULSE_IN pins, append new pulse data to existing lists.
        For other pins, overwrite with new values. Pins that are not set up,
        like the removed pins of an earlier run, are ignored.
        """
        for gpio, data in received_dict.items():
            if gpio not in self.receive_dict:
                continue
            if gpio not in self.pulse_in_pins:
                self.receive_dict[gpio] = data
            elif isinstance(data, list) and data:
                self.receive_dict[gpio].extend(data)

    def _read_pin_data(self, gpio: str):
        """
        Read pin data with clear-after-read behavior for PULSE_IN pins.
        For PULSE_IN pins, return accumulated data and clear the buffer.
        For other pins, return current value.
        """
        if gpio in self.pulse_in_pins:
            data = self.receive_dict[gpio].copy()
            self.receive_dict[gpio].clear()
            return data
        return self.receive_dict[gpio]


def create_pico(port: str | None = None):
    try:
        return Pico(port=port)
    except (serial.serialutil.SerialException, FileNotFoundError, OSError) as e:
        logger.warning(f"Failed to create Pico instance: {e}. "
                       f"Pico hardware not available.")
        return None


def get_pico():
    """ The Pico, opened at the first call, so that importing this module
    opens no serial port; None if no Pico is connected. """
    global instance
    if instance is None:
        instance = create_pico()
    return instance


def reset_pico(port: str | None = None):
    global instance
    old = instance
    instance = None
    if old is not None:
        try:
            old.stop()
        except Exception as e:
            logger.warning(f"Failed to stop old Pico instance: {e}")
    instance = create_pico(port=port)
    return instance


class OdometerPico:
    """
    Odometric part to measure the speed usually through hall sensors sensing
    magnets attached to the drive system. Based on Pico part that delivers a
    pulse-in list of high/lo state changes.
    """

    def __init__(
        self,
        pin_id: str,
        tick_per_meter=75,
        weight=0.5,
        maxlen=10,
        auto_clear=True,
        debug=False,
        use_pio=True,
        frequency=20_000,
        zero_speed_threshold_ms=200,
    ):
        """
        :param pin_id: pin identifier like "PICO.BCM.18"
        :param tick_per_meter: how many signals per meter
        :param weight: weighting of current measurement in average speed
                        calculation
        :param maxlen: maximum number of pulse timings to store
        :param auto_clear: whether to clear pulse buffer after reading
        :param debug: if debug info should be printed
        :param use_pio: if True, use PIO-based counter (cycle counts)
        :param frequency: PIO frequency in Hz (default 20kHz, use_pio)
        :param zero_speed_threshold_ms: time in ms after which speed is
                                        set to zero when no pulses received
        """
        from donkeycar.parts.pins import pulse_in_pin_by_id

        self.use_pio = use_pio
        self.frequency = frequency

        self.pulse_pin = pulse_in_pin_by_id(
            pin_id, maxlen=maxlen, auto_clear=auto_clear, use_pio=use_pio
        )

        start_kwargs = {"maxlen": maxlen, "auto_clear": auto_clear}
        if use_pio:
            start_kwargs["frequency"] = frequency
        self.pulse_pin.start(**start_kwargs)

        self._tick_per_meter = tick_per_meter
        self._weight = weight
        self._max_speed = 0.0
        self._distance = 0
        self._debug_data = dict(tick=[], time=[])

        # Scale for speed calculation (same for both modes)
        self.scale = 1.0e6 / self._tick_per_meter
        # Conversion factor: PIO mode uses cycle counts, regular mode uses us
        self.cycles_to_us = 2_000_000.0 / frequency if use_pio else 1.0

        # Weighted average speed (member variable)
        self._avg_speed = 0.0

        # Time tracking for zero-pulse handling
        self._last_pulse_time = time.time()
        self._zero_speed_threshold = zero_speed_threshold_ms / 1000.0

        self._debug = debug
        logger.info(
            f"OdometerPico added with pin_id: {pin_id}, "
            f"tick_per_meter: {tick_per_meter}, weight: {weight}, "
            f"maxlen: {maxlen}, auto_clear: {auto_clear}, "
            f"use_pio: {use_pio}, frequency: {frequency}Hz, "
            f"zero_speed_threshold: {zero_speed_threshold_ms}ms"
        )

    def _update_weighted_average(self, inst_speed: float) -> float:
        """
        Update weighted average speed with new instantaneous speed.

        :param inst_speed: Current instantaneous speed measurement
        :return: Updated average speed
        """
        self._avg_speed = (
            self._weight * inst_speed + (1.0 - self._weight) * self._avg_speed
        )
        return self._avg_speed

    def run(self):
        """
        Calculate speed based on pulse timing.

        When pulses come in:
        - Count them for distance calculation
        - Calculate instantaneous speed from latest pulse
        - Update weighted average speed

        When no pulses come in:
        - Estimate upper bound speed based on time since last pulse
        - Set speed to zero after threshold timeout
        - Do NOT increment distance

        For PIO mode: converts raw cycle counts to microseconds first
        For regular mode: pulse values are already in microseconds

        :return: (speed, inst_speed, distance) tuple
        """
        current_time = time.time()
        pulse_in = self.pulse_pin.read_pulses() or []
        logger.debug(f"Raw pulse_in: {pulse_in}")

        # Convert to microseconds (PIO: cycles->us, non-PIO: already us)
        pulse_in_us = \
            [int(p * self.cycles_to_us) for p in pulse_in] if pulse_in else []
        speed = 0.0
        inst_speed = 0.0

        if pulse_in_us:
            # Pulses received - process them
            # Count pulses for distance (accurate!)
            self._distance += len(pulse_in_us)

            # Calculate instantaneous speed from last pulse
            inst_speed = self.scale / pulse_in_us[-1]

            # Update weighted average speed
            speed = self._update_weighted_average(inst_speed)

            self._max_speed = max(self._max_speed, speed)
            self._last_pulse_time = current_time

            if self._debug:
                self._debug_data["time"].append(current_time)
                self._debug_data["tick"].append(pulse_in_us)
        else:
            # No pulses received - estimate upper bound speed
            time_since_pulse = current_time - self._last_pulse_time

            if time_since_pulse < self._zero_speed_threshold:
                # Estimate speed based on time gap (upper bound)
                # Convert time to microseconds
                time_gap_us = time_since_pulse * 1.0e6
                inst_speed = self.scale / time_gap_us
                # Cap instantaneous speed to current average speed, we are 
                # definitely slowing down
                inst_speed = min(inst_speed, self._avg_speed)

                # Update weighted average with estimated inst speed
                speed = self._update_weighted_average(inst_speed)
            else:
                # Timeout reached - set speed to zero
                inst_speed = 0.0
                speed = 0.0
                self._avg_speed = 0.0

        distance = float(self._distance) / float(self._tick_per_meter)
        time_since = (current_time - self._last_pulse_time) * 1000
        logger.debug(
            f"Speed: {speed:.2f} InstSpeed: {inst_speed:.2f} "
            f"Distance: {distance:.2f} Time since pulse: {time_since:.1f}ms"
        )
        return speed, inst_speed, distance

    def shutdown(self):
        """
        Donkey parts interface
        """
        logger.info(
            f"Shutting down OdometerPico, ticks {self._distance}, maximum "
            f"speed {self._max_speed:4.2f}, total distance "
            f"{self._distance / self._tick_per_meter:4.2f}"
        )
        self.pulse_pin.stop()
        if self._debug:
            from os import getcwd, path
            from json import dump

            path = path.join(getcwd(), "odo.json")
            with open(path, "w") as outfile:
                dump(self._debug_data, outfile, indent=4)
