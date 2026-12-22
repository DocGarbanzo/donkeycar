"""
The car of donkeycar/templates/simulator.yaml: its loop for the option and
config combinations the simulator template supports, and the car built
and driven with a fake simulator that keeps the steering and throttle it
is sent, steered by a scripted gamepad or the web page.
"""
import logging
import os
import sys
import types
from unittest import mock

import numpy as np
import pytest

from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.controls.device import ControlChange
from donkeycar.parts.tub_v2 import TubWriter
from donkeycar.parts.web_controller.web import LocalWebController
from donkeycar.tests.drive_harness import (
    CONTROLLER_FACTORY, load_template_config, run_passes)
from donkeycar.tests.fake_js import FakeInputController

CAR_FILE = os.path.join(TEMPLATES_PATH, 'simulator.yaml')
#: without a pilot nothing writes the pilot steering and throttle, as in
#: simulator.py
NO_PILOT = [('DriveMode', 'pilot/angle'), ('DriveMode', 'pilot/throttle')]
#: JOYSTICK_MAX_THROTTLE of the central config
SCALE = 0.5


class FakeGym:
    """ Stands in for the simulator: keeps what it is sent and gives a
    black camera image. """
    def __init__(self, **settings):
        self.settings = settings
        self.received = []

    @classmethod
    def at_host(cls, **settings):
        """ As DonkeyGymEnv.at_host, which the car yaml names. """
        return cls(**settings)

    def run_threaded(self, steering, throttle):
        self.received.append((steering, throttle))
        return np.zeros((120, 160, 3), dtype=np.uint8)

    def update(self):
        pass


@pytest.fixture
def car_dir(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    gym = types.ModuleType('donkeycar.parts.dgym')
    gym.DonkeyGymEnv = FakeGym
    monkeypatch.setitem(sys.modules, 'donkeycar.parts.dgym', gym)
    logging.disable(logging.WARNING)
    yield tmp_path
    logging.disable(logging.NOTSET)


def config(car_dir, **settings):
    """ The central config without DONKEY_GYM, which the simulator car does
    not need, and with the settings, as myconfig.py would set them. """
    return load_template_config(str(car_dir), WEB_CONTROL_PORT=0,
                                **settings)


def plan_of(cfg, options=None):
    return CarBuilder(cfg, CAR_FILE, options or {}).plan()


def unwritten(plan):
    return [(link.reader, link.key)
            for link in CarLoopAnalyzer(plan).unwritten_inputs()]


@pytest.mark.parametrize('options, settings, expected', [
    ({}, {}, NO_PILOT),
    ({}, {'USE_JOYSTICK_AS_DEFAULT': False}, NO_PILOT),
    ({'js': True}, {'USE_JOYSTICK_AS_DEFAULT': False}, NO_PILOT),
    ({}, {'AUTO_RECORD_ON_THROTTLE': False}, NO_PILOT),
    ({}, {'CONTROLLER_TYPE': 'MM1'}, NO_PILOT),
    ({}, {'USE_NETWORKED_JS': True}, NO_PILOT),
    ({}, {'DONKEY_GYM': True, 'SIM_RECORD_LOCATION': True}, NO_PILOT),
    ({}, {'TRAIN_BEHAVIORS': True}, NO_PILOT),
    ({}, {'USE_FPV': True, 'PUB_CAMERA_IMAGES': True}, NO_PILOT),
    ({'model': 'pilot.h5'}, {}, []),
    ({'model': 'pilot.h5'}, {'TRAIN_BEHAVIORS': True,
                             'RECORD_DURING_AI': True}, []),
    ({'model': 'pilot.h5'}, {'TRAIN_LOCALIZER': True,
                             'STOP_SIGN_DETECTOR': True}, []),
    # the status LED shows the pilot's states, which need a pilot
    ({'model': 'pilot.h5'}, {'HAVE_RGB_LED': True},
     [('LedConditionLogic', 'behavior/state'),
      ('LedConditionLogic', 'pilot/loc')]),
    # recording during the pilot records the pilot steering
    ({}, {'RECORD_DURING_AI': True},
     NO_PILOT + [('tub_writer', 'pilot/angle'),
                 ('tub_writer', 'pilot/throttle')]),
])
def test_inputs_that_no_part_writes(car_dir, options, settings, expected):
    assert unwritten(plan_of(config(car_dir, **settings), options)) \
        == expected


def test_the_simulator_drives_without_donkey_gym(car_dir):
    plan = plan_of(config(car_dir, DONKEY_GYM=False, CAMERA_TYPE='PICAM'))
    names = [p.name for p in plan.parts]
    assert names[0] == 'simulator' and 'camera' not in names


@pytest.mark.parametrize('loop_hz', [20, 50])
def test_the_simulator_is_made_at_any_loop_rate(car_dir, loop_hz):
    # the car yaml passes no loop_hz, so DonkeyGymEnv.at_host checks no rate
    cfg = config(car_dir, DRIVE_LOOP_HZ=loop_hz)
    car = CarBuilder(cfg, CAR_FILE).build()
    assert car.loop['rate_hz'] == loop_hz
    assert gym_of(car.vehicle).settings['sim_path'] == cfg.DONKEY_SIM_PATH
    tub_of(car.vehicle).close()


@pytest.mark.parametrize('options, settings, controller', [
    ({}, {}, True), ({'js': True}, {'USE_JOYSTICK_AS_DEFAULT': False}, True),
    ({}, {'USE_JOYSTICK_AS_DEFAULT': False}, False)])
def test_the_gamepad_or_the_web_page(car_dir, options, settings,
                                     controller):
    names = [p.name for p in plan_of(config(car_dir, **settings), options)
             .parts]
    assert ('controller_events' in names) == controller
    assert ('web_controller' in names) == (not controller)
    assert ('EraseLastNRecords' in names) == controller


def test_the_meta_option_is_tub_metadata(car_dir):
    cfg = config(car_dir)
    car = CarBuilder(cfg, CAR_FILE, {'meta': 'driver:alice,track:home'})
    tub = tub_of(car.build().vehicle)
    assert tub.manifest.metadata == {'driver': 'alice', 'track': 'home'}
    tub.close()


def tub_of(vehicle):
    return next(e['part'] for e in vehicle.parts
                if isinstance(e['part'], TubWriter)).tub


def gym_of(vehicle):
    return next(e['part'] for e in vehicle.parts
                if isinstance(e['part'], FakeGym))


def stick(pad, axis, value):
    return lambda: pad.changes.append(ControlChange(None, None, axis, value))


def test_the_gamepad_drives_the_simulator_and_is_recorded(car_dir):
    """ The user drives from the start, without pressing the mode button
    first.  The simulator gets this pass's steering and throttle in the
    next pass; throttle records, by AUTO_RECORD_ON_THROTTLE. """
    pad = FakeInputController()
    with mock.patch(CONTROLLER_FACTORY, return_value=pad):
        vehicle = CarBuilder(config(car_dir), CAR_FILE).build().vehicle
    steps = [stick(pad, 'left_stick_horz', 0.5),
             stick(pad, 'right_stick_vert', -1.0), lambda: None]
    run_passes(vehicle, steps)
    tub = tub_of(vehicle)
    records = [(r['user/angle'], r['user/throttle']) for r in tub]
    tub.close()
    assert gym_of(vehicle).received == [(None, None), (0.5, None),
                                        (0.5, SCALE)]
    assert records == [(0.5, SCALE), (0.5, SCALE)]


class FakePilot:
    """ A pilot that always steers 0.3 and drives 0.4. """
    def load(self, model_path):
        self.loaded = model_path

    def run(self, image):
        return 0.3, 0.4

    def shutdown(self):
        pass


def test_the_pilot_drives_from_the_web_page(car_dir):
    cfg = config(car_dir, USE_JOYSTICK_AS_DEFAULT=False, AI_THROTTLE_MULT=2)
    model = car_dir / 'pilot.h5'
    model.write_text('')

    def autopilot(parts):
        web = next(p for p in parts if isinstance(p, LocalWebController))
        web.mode = 'local'
    with mock.patch('donkeycar.utils.get_model_by_type',
                    return_value=FakePilot()):
        vehicle = CarBuilder(cfg, CAR_FILE, {'model': str(model)}) \
            .build().vehicle
    run_passes(vehicle, [lambda: None] * 2, on_start=autopilot)
    tub_of(vehicle).close()
    parts = {e['name']: e['part'] for e in vehicle.parts}
    # the reloader of common/pilot.yaml reloads the model of the pilot
    assert parts['PilotReloader'].pilot is parts['pilot'].model
    assert gym_of(vehicle).received == [(None, None), (0.3, 0.8)]
    assert vehicle.mem['run_pilot'] is True
