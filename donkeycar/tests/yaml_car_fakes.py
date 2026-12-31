"""
Stand-ins for the hardware of the donkey3 and donkey5 cars, to build their
car yaml files on a computer without that hardware and run their loops.

Not named test_*.py: this is the fixture of the template tests.

The RC receivers stay real: only their input pins are replaced, by pins
whose duty cycle a test sets.  The pwm steering and throttle stay real as
well and drive fake pins or fake PCA9685 boards.  Every other part that
reads hardware is replaced through the part factory.
"""
import json
import logging
import os
from collections.abc import Callable
from typing import Any

import numpy as np
import pytest

import donkeycar as dk
from donkeycar.assembly import factory
from donkeycar.assembly.builder import CarAssembly, CarBuilder
from donkeycar.config import TEMPLATES_PATH

# duty cycles of an RC channel: 6% is full left / reverse, 9% the center
# and 12% full right / forward
RC_MIN, RC_CENTER, RC_MAX = 0.06, 0.09, 0.12
IMAGE_VALUE = 100
SPEED, INST_SPEED, VOLTAGE = 1.5, 1.6, 7.4
ACCEL, GYRO, EULER, POS = [0.1, 0.2, 9.8], [0.0, 0.0, 0.5], [1, 2, 3], [4, 5]
HZ = 20
PILOT_ANGLE, PILOT_THROTTLE = -0.5, 0.4


class FakeModel:
    """
    Stands in for the model of a pilot: fixed outputs, keeps what it read
    and the configuration it was made with, and reads the inputs that the
    real model of its type reads.
    """
    def __init__(self, real: Any, cfg: Any) -> None:
        """
        :param real: the real model of the type, for use_lap_pct() and
                     use_imu()
        :param cfg:  the configuration the model was made with
        """
        self.lap_pct, self.imu = real.use_lap_pct(), real.use_imu()
        self.cfg = cfg
        self.received: list[tuple] = []
        self.loaded: list[str] = []
        self.resets = 0

    def use_lap_pct(self) -> bool:
        return self.lap_pct

    def use_imu(self) -> bool:
        return self.imu

    def run(self, *inputs: Any) -> tuple[float, float]:
        self.received.append(inputs)
        return PILOT_ANGLE, PILOT_THROTTLE

    def reset(self) -> None:
        self.resets += 1

    def update(self, other: Any) -> None:
        pass

    def load(self, model_path: str) -> None:
        self.loaded.append(model_path)

    def shutdown(self) -> None:
        pass


def fake_models(monkeypatch: Any) -> None:
    """ Make pilots get a FakeModel instead of the model of their type. """
    from donkeycar import utils
    real = utils.get_model_by_type
    monkeypatch.setattr(utils, 'get_model_by_type', lambda model_type, cfg:
                        FakeModel(real(model_type, cfg), cfg))


def add_model(cfg: Any, model_type: str = 'linear', name: str = 'pilot_1',
              **trained: Any) -> str:
    """
    An empty model file and its pilot database entry with the type and
    the settings it was trained with.

    :return: the path of the model file
    """
    os.makedirs(cfg.MODELS_PATH, exist_ok=True)
    path = os.path.join(cfg.MODELS_PATH, f'{name}.tflite')
    open(path, 'w').close()
    entry = {'Name': name, 'Type': model_type, 'Config': trained}
    with open(os.path.join(cfg.MODELS_PATH, 'database.json'), 'w') as f:
        json.dump([entry], f)
    return path


@pytest.fixture
def keep_log_level() -> Any:
    """ The donkeycar logger, with its level restored after the test. """
    package_logger = logging.getLogger('donkeycar')
    level = package_logger.level
    yield package_logger
    package_logger.setLevel(level)


class RcSignals(dict):
    """ The duty cycle of each RC receiver pin, by pin id. """
    def pin(self, pin_id: Any) -> 'FakeInputPin':
        self.setdefault(pin_id, RC_CENTER)
        return FakeInputPin(self, pin_id)


class FakeInputPin:
    """ An input pwm pin whose duty cycle the RcSignals hold. """
    def __init__(self, signals: RcSignals, pin_id: Any) -> None:
        self.signals, self.pin_id = signals, pin_id

    def start(self) -> None:
        pass

    def duty_cycle(self) -> float:
        return self.signals[self.pin_id]

    def stop(self) -> None:
        pass


class FakeOutput:
    """ A pwm pin, digital pin or PCA9685 board that keeps what it got. """
    def __init__(self, *args: Any, **kwargs: Any) -> None:
        # the pin id of a pin made by pins.pwm_pin_by_id
        self.pin_id = kwargs.get('pin_id', args[0] if args else None)
        self.duties: list[float] = []
        self.pulses: list[int] = []
        self.states: list[Any] = []

    def start(self, *args: Any) -> None:
        pass

    def duty_cycle(self, duty: float) -> None:
        self.duties.append(duty)

    def set_pulse(self, pulse: int) -> None:
        self.pulses.append(pulse)

    def output(self, state: Any) -> None:
        self.states.append(state)

    def stop(self) -> None:
        pass

    def shutdown(self) -> None:
        pass


class FakePart:
    """ A hardware part that returns fixed values. """
    VALUES: Any = None

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        self.kwargs = kwargs
        self.received: list[tuple] = []

    def update(self) -> None:
        pass

    def run(self, *inputs: Any) -> Any:
        self.received.append(inputs)
        return self.VALUES

    def run_threaded(self, *inputs: Any) -> Any:
        return self.run(*inputs)

    def shutdown(self) -> None:
        pass


class FakeCamera(FakePart):
    def run(self, *inputs: Any) -> np.ndarray:
        shape = (self.kwargs['image_h'], self.kwargs['image_w'],
                 self.kwargs['image_d'])
        return np.full(shape, IMAGE_VALUE, dtype=np.uint8)


class FakeOdometer(FakePart):
    """ Drives at constant speed, 0.1 m per loop. """
    def run(self, *inputs: Any) -> tuple:
        self.received.append(inputs)
        return SPEED, INST_SPEED, 0.1 * len(self.received)


class FakeLapTimer(FakePart):
    def run(self, distance: float) -> tuple:
        return 0, distance, False

    def to_list(self) -> list:
        return []


class FakeBno055(FakePart):
    VALUES = (EULER, ACCEL, GYRO, POS)


class FakeMpu6050(FakePart):
    VALUES = (ACCEL, GYRO)


class FakeVoltmeter(FakePart):
    VALUES = (VOLTAGE, 0.9)


class FakeThrottledChecker(FakePart):
    VALUES = False


class FakeStreamer(FakePart):
    pass


HARDWARE = {
    'camera.PiCamera': FakeCamera,
    'camera.FrameStreamer': FakeStreamer,
    'pico.OdometerPico': FakeOdometer,
    'sensor.Odometer': FakeOdometer,
    'sensor.LapTimer': FakeLapTimer,
    'sensor.Voltmeter': FakeVoltmeter,
    'sensor.IsThrottledChecker': FakeThrottledChecker,
    'imu.BNO055Ada': FakeBno055,
    'imu.Mpu6050Ada': FakeMpu6050,
    'led_status.LEDStatusPi': FakePart,
    'led_status.LEDStatus': FakePart,
    'pins.pwm_pin_by_id': FakeOutput,
    'actuator.PCA9685': FakeOutput,
}


def fake_types(monkeypatch: Any, fakes: dict[str, Any]) -> None:
    """ Make the part factory build the fakes for their yaml type names
    and the real part for any other type. """
    resolve = factory.resolve_type
    monkeypatch.setattr(factory, 'resolve_type',
                        lambda name: fakes.get(name) or resolve(name))


def fake_hardware(monkeypatch: Any, signals: RcSignals,
                  extra: dict[str, Any] | None = None) -> None:
    """
    Make the part factory build fakes for the hardware types and let the
    RC receivers read the signals.

    :param extra: more types to replace, by yaml type name
    """
    fake_types(monkeypatch, {**HARDWARE, **(extra or {})})
    monkeypatch.setattr('donkeycar.parts.actuator.input_pwm_pin_by_id',
                        signals.pin)
    monkeypatch.setattr('donkeycar.parts.actuator.output_pin_by_id',
                        FakeOutput)
    monkeypatch.setattr('donkeycar.parts.actuator.time.sleep',
                        lambda seconds: None)


def template(name: str) -> str:
    """ The path of a shipped car yaml file. """
    return os.path.join(TEMPLATES_PATH, name)


def car_config(car_dir: Any, **settings: Any) -> Any:
    """ The central config with the settings of a myconfig.py. """
    with open(os.path.join(car_dir, 'myconfig.py'), 'w') as f:
        f.writelines(f'{key} = {value!r}\n' for key, value in
                     settings.items())
    return dk.load_config(car_path=str(car_dir))


def plan(cfg: Any, car_file: str, **options: Any) -> Any:
    """ The plan of a shipped car yaml file. """
    return CarBuilder(cfg, template(car_file), options).plan()


def build(cfg: Any, car_file: str, **options: Any) -> CarAssembly:
    """ Build the car of a shipped car yaml file. """
    return CarBuilder(cfg, template(car_file), options).build()


def run_loops(assembly: CarAssembly, count: int,
              before: Callable[[int], None] | None = None) -> None:
    """
    Run the vehicle loop count times without starting the part threads;
    `before` is called with the loop number before each loop.
    """
    before = before or (lambda loop: None)
    for loop in range(count):
        before(loop)
        assembly.vehicle.update_parts()


def part(assembly: CarAssembly, name: str) -> Any:
    """ The part of the vehicle with the plan name. """
    parts = {entry['name']: entry['part'] for entry in assembly.vehicle.parts}
    return parts[name]


def shut_down(assembly: CarAssembly) -> None:
    """ Shut the parts down, which closes the tub. """
    for entry in assembly.vehicle.parts:
        getattr(entry['part'], 'shutdown', lambda: None)()


def unwritten(plan: Any) -> list[tuple[str, str]]:
    """ The inputs that no part writes, as (part name, key). """
    from donkeycar.assembly.analyzer import CarLoopAnalyzer
    return [(link.reader, link.key) for link in
            CarLoopAnalyzer(plan).unwritten_inputs()]

