"""
The square car yaml: the web controller moves a square in a fake camera
image, a pilot of DEFAULT_MODEL_TYPE drives in pilot modes and a tub
records the loop.
"""
import os

import pytest

import donkeycar as dk
from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.simulation import SquareDriveMode, SquarePosition
from donkeycar.parts.drive_mode import PilotCondition
from donkeycar.parts.tub_v2 import Tub

CAR_FILE = os.path.join(TEMPLATES_PATH, 'square.yaml')
PARTS = ['camera', 'web_controller', 'PilotCondition', 'pilot',
         'drive_mode', 'square_x', 'square_y', 'tub_writer']


@pytest.fixture
def cfg(tmp_path):
    cfg = dk.load_config(car_path=str(tmp_path))
    os.makedirs(cfg.DATA_PATH)
    cfg.WEB_CONTROL_PORT = 0
    cfg.SQUARE_MAX_LOOPS = 3
    return cfg


@pytest.mark.parametrize('options', [{}, {'model': 'pilot.keras'}])
def test_every_input_is_written(cfg, options):
    plan = CarBuilder(cfg, CAR_FILE, options).plan()
    assert [p.name for p in plan.parts] == PARTS
    assert CarLoopAnalyzer(plan).unwritten_inputs() == []


def test_the_loop_runs_at_the_square_settings(cfg):
    car = CarBuilder(cfg, CAR_FILE)
    assert car.loop_settings() == {'rate_hz': cfg.SQUARE_DRIVE_LOOP_HZ,
                                   'max_loop_count': 3}


def test_square_parts():
    assert PilotCondition().run('user') is False
    assert PilotCondition().run('local') is True
    assert [SquarePosition().run(v) for v in (-1, 0, 0.5, 1)] == \
        [0, 100, 150, 200]
    mode = SquareDriveMode()
    assert mode.run('user', 0.1, 0.2, 0.3, 0.4) == (0.1, 0.2)
    assert mode.run('local_angle', 0.1, 0.2, 0.3, 0.4) == (0.3, 0.2)
    assert mode.run('local', 0.1, 0.2, 0.3, 0.4) == (0.3, 0.4)


def part(car, name):
    return next(p['part'] for p in car.vehicle.parts if p['name'] == name)


def run_square(cfg, mode, angle, throttle, options=None):
    """ Run the car with the web controller set to mode, angle, throttle
    and recording on; return the car and the records of its tub. """
    car = CarBuilder(cfg, CAR_FILE, options or {}).build()
    controller = part(car, 'web_controller')
    controller.mode, controller.recording = mode, True
    controller.angle, controller.throttle = angle, throttle
    car.start()
    (tub_dir,) = os.listdir(cfg.DATA_PATH)
    tub = Tub(os.path.join(cfg.DATA_PATH, tub_dir), read_only=True)
    records = list(tub)
    tub.close()
    return car, records


def test_auto_steer_takes_the_user_throttle(cfg):
    car, _ = run_square(cfg, 'local_angle', 0.5, -0.25)
    memory = car.vehicle.mem
    assert memory['angle'] == memory['pilot/angle']
    assert memory['throttle'] == -0.25


def test_user_moves_the_square_and_is_recorded(cfg):
    car, records = run_square(cfg, 'user', 0.5, -0.25)
    memory = car.vehicle.mem
    assert (memory['angle'], memory['throttle']) == (0.5, -0.25)
    assert (memory['square/angle'], memory['square/throttle']) == (150, 75)
    assert memory['run_pilot'] is False
    assert memory.get(['pilot/angle']) == [None]
    assert len(records) == memory['tub/num_records'] == 3
    assert [r['square/angle'] for r in records] == [150] * 3
    assert [r['user/throttle'] for r in records] == [-0.25] * 3
    # the camera draws the square where the previous loop put it
    image = memory['cam/image_array']
    assert image[75, 150].tolist() == [255, 0, 0]


def test_pilot_drives_in_pilot_mode(cfg):
    car, records = run_square(cfg, 'local', 0.5, -0.25)
    memory = car.vehicle.mem
    assert memory['run_pilot'] is True
    assert memory['angle'] == memory['pilot/angle']
    assert memory['throttle'] == memory['pilot/throttle']
    assert records[-1]['pilot/angle'] == pytest.approx(memory['pilot/angle'])


def test_pilot_loads_the_model_option(cfg, monkeypatch):
    from donkeycar.parts.keras import KerasPilot
    loaded = []
    monkeypatch.setattr(KerasPilot, 'load',
                        lambda self, path: loaded.append(path))
    for options in ({'model': 'pilot.keras'}, {}):
        part(CarBuilder(cfg, CAR_FILE, options).build(), 'tub_writer').close()
    assert loaded == ['pilot.keras']


def test_each_run_records_into_a_new_tub(cfg):
    for _ in range(2):
        part(CarBuilder(cfg, CAR_FILE).build(), 'tub_writer').close()
    assert sorted(d.split('_')[1] for d in os.listdir(cfg.DATA_PATH)) == \
        ['1', '2']
