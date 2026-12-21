"""
The car of donkeycar/templates/basic.yaml and its calibrate command
basic_calibrate.yaml: their loops for the option and config combinations
the basic template supports, and the cars built and driven with a mock
camera, a scripted gamepad or RC receiver and a recording drivetrain.
test_basic_rc.py checks the RC receiver of this car further.
"""
import logging
import os
from unittest import mock

import pytest

from donkeycar.assembly.analyzer import CarLoopAnalyzer
from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.controls.device import ControlChange
from donkeycar.parts.controls.events import InputControllerEvents
from donkeycar.parts.controls.rc import RCReceiver
from donkeycar.parts.tub_v2 import TubWriter
from donkeycar.parts.web_controller.web import LocalWebController
from donkeycar.tests.drive_harness import (
    CONTROLLER_FACTORY, driving, load_template_config, run_passes)
from donkeycar.tests.fake_js import FakeInputController
from donkeycar.tests.fake_rc import FakePigpioDevice

CAR_FILE = os.path.join(TEMPLATES_PATH, 'basic.yaml')
CALIBRATE_FILE = os.path.join(TEMPLATES_PATH, 'basic_calibrate.yaml')
#: without a pilot nothing writes the pilot steering and throttle, as in
#: basic.py
NO_PILOT = [('DriveMode', 'pilot/angle'), ('DriveMode', 'pilot/throttle')]
#: JOYSTICK_MAX_THROTTLE of the central config
SCALE = 0.5


@pytest.fixture
def car_dir(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    logging.disable(logging.WARNING)
    yield tmp_path
    logging.disable(logging.NOTSET)


def config(car_dir, **settings):
    """ The central config with a mock camera and drivetrain, a web port
    any free port, and the settings, as myconfig.py would set them. """
    return load_template_config(str(car_dir), WEB_CONTROL_PORT=0,
                                **settings)


def unwritten(cfg, car_file=CAR_FILE, options=None):
    plan = CarBuilder(cfg, car_file, options or {}).plan()
    return [(link.reader, link.key)
            for link in CarLoopAnalyzer(plan).unwritten_inputs()]


def part_names(cfg, options=None):
    return [p.name for p in CarBuilder(cfg, CAR_FILE, options or {})
            .plan().parts]


@pytest.mark.parametrize('options, settings, expected', [
    ({}, {}, NO_PILOT),
    ({}, {'USE_RC': True}, NO_PILOT),
    ({}, {'USE_JOYSTICK_AS_DEFAULT': False}, NO_PILOT),
    ({}, {'USE_NETWORKED_JS': True}, NO_PILOT),
    ({}, {'CAMERA_TYPE': 'PICAM', 'DRIVE_TRAIN_TYPE': 'I2C_SERVO'}, NO_PILOT),
    ({}, {'DONKEY_GYM': True}, NO_PILOT),
    # a pilot drive is not recorded, so the web page's record count is not
    # written, as in basic.py
    ({'model': 'pilot.h5'}, {}, [('web_controller', 'tub/num_records')]),
    ({'model': 'pilot.h5'}, {'TRANSFORMATIONS': ['CROP']},
     [('web_controller', 'tub/num_records')]),
    ({'model': 'pilot.h5'}, {'RECORD_DURING_AI': True, 'USE_RC': True}, []),
])
def test_inputs_that_no_part_writes(car_dir, options, settings, expected):
    assert unwritten(config(car_dir, **settings), options=options) \
        == expected


def test_the_rc_receiver_replaces_the_gamepad(car_dir):
    names = part_names(config(car_dir, USE_RC=True))
    assert names[1:7] == ['controller_events', 'user_steering',
                          'user_throttle', 'wiper_switch', 'web_controller',
                          'PilotCondition']
    assert 'mapper' not in names and names[-1] == 'wiper'


def test_the_events_get_the_rc_receiver_whatever_the_controller_type(
        car_dir):
    """ USE_RC reads the receiver whatever CONTROLLER_TYPE says. """
    made = []

    def receiver(**kwargs):
        made.append(RCReceiver(device=FakePigpioDevice(), **kwargs))
        return made[-1]
    pad = FakeInputController()
    patches = [mock.patch('donkeycar.parts.controls.factory.RCReceiver',
                          receiver),
               mock.patch(CONTROLLER_FACTORY, return_value=pad)]
    cfg = config(car_dir, USE_RC=True, CONTROLLER_TYPE='xbox')
    found = []
    with driving(CAR_FILE, cfg, [lambda: None], patches,
                 on_start=found.extend):
        pass
    controllers = [p._controller for p in found
                   if isinstance(p, InputControllerEvents)]
    assert len(made) == 1
    assert pad not in controllers and made[0] in controllers


@pytest.mark.parametrize('settings, transformed', [
    ({}, False), ({'TRANSFORMATIONS': ['CROP']}, True),
    ({'POST_TRANSFORMATIONS': ['CROP']}, True)])
def test_the_pilot_transforms_the_camera_image_itself(car_dir, settings,
                                                      transformed):
    """ The pilot applies the transformations itself (see test_pilot.py),
    so the car has no transformation part, whatever the settings. """
    plan = CarBuilder(config(car_dir, **settings), CAR_FILE,
                      {'model': 'pilot.h5'}).plan()
    pilot = next(p for p in plan.parts if p.name == 'pilot')
    assert pilot.inputs == ['cam/image_array']
    assert pilot.entry['type'] == 'pilot_loader.Pilot'
    assert 'ImageTransformations' not in [p.name for p in plan.parts]


def test_the_drivetrain_of_drive_train_type(car_dir):
    cfg = config(car_dir, DRIVE_TRAIN_TYPE='I2C_SERVO')
    plan = CarBuilder(cfg, CAR_FILE).plan()
    drivetrain = [(p.name, p.inputs) for p in plan.parts
                  if p.name in ('steering', 'throttle')]
    assert drivetrain == [('steering', ['steering']),
                          ('throttle', ['throttle'])]


def close_tubs(parts):
    for part in parts:
        if isinstance(part, TubWriter):
            part.close()


def tub_records(parts):
    tub = next(p for p in parts if isinstance(p, TubWriter)).tub
    return [(r.get('user/angle'), r.get('user/throttle'), r['user/mode'])
            for r in tub]


class TestTheGamepad:
    """ USE_JOYSTICK_AS_DEFAULT with an xbox pad: A toggles the pilot
    mode, B recording, the sticks drive. """

    @pytest.fixture
    def cfg(self, car_dir):
        return config(car_dir, CONTROLLER_TYPE='xbox')

    @pytest.fixture
    def pad(self):
        return FakeInputController()

    def drive(self, cfg, pad, steps):
        patch = mock.patch(CONTROLLER_FACTORY, return_value=pad)
        with driving(CAR_FILE, cfg, steps, [patch]) as (drivetrain, parts):
            return drivetrain.received, tub_records(parts)

    @staticmethod
    def press(pad, button):
        return lambda: pad.changes.extend([
            ControlChange(button, 1, None, None),
            ControlChange(button, 0, None, None)])

    @staticmethod
    def stick(pad, axis, value):
        return lambda: pad.changes.append(
            ControlChange(None, None, axis, value))

    def modes(self, cfg, pad, steps):
        """ The mode and recording after the pass of each step. """
        seen = []

        def look():
            seen.append((memory['user/mode'], memory['recording']))
        patch = mock.patch(CONTROLLER_FACTORY, return_value=pad)
        with patch:
            vehicle = CarBuilder(cfg, CAR_FILE).build().vehicle
        memory = vehicle.mem
        # each step but the first looks at the pass before it
        looked = [lambda s=s: (look(), s()) for s in steps[1:]] + [look]
        parts = run_passes(vehicle, steps[:1] + looked)
        close_tubs(parts)
        return seen

    def test_the_mode_toggle_sticks(self, cfg, pad):
        idle = lambda: None  # noqa: E731
        a = self.press(pad, 'a_button')
        seen = self.modes(cfg, pad, [idle, a, idle, a, idle])
        assert [mode for mode, _ in seen] == [
            'user', 'local_angle', 'local_angle', 'local', 'local']

    def test_the_recording_toggle_sticks(self, cfg, pad):
        idle = lambda: None  # noqa: E731
        b = self.press(pad, 'b_button')
        seen = self.modes(cfg, pad, [idle, b, idle, b, idle])
        assert [recording for _, recording in seen] == [
            False, True, True, False, False]

    def test_the_sticks_drive_and_the_drive_is_recorded(self, cfg, pad):
        """ The throttle is scaled by JOYSTICK_MAX_THROTTLE and turned by
        JOYSTICK_THROTTLE_DIR; B starts recording. """
        steps = [self.press(pad, 'b_button'),
                 self.stick(pad, 'left_stick_horz', 0.5),
                 self.stick(pad, 'right_stick_vert', -1.0)]
        received, records = self.drive(cfg, pad, steps)
        assert received == [(None, None), (0.5, None), (0.5, SCALE)]
        assert records == [(None, None, 'user'), (0.5, None, 'user'),
                           (0.5, SCALE, 'user')]


class TestTheRCReceiver:
    """ USE_RC: three GPIO channels, steering, throttle and the wiper
    switch, passed on unscaled. """

    @pytest.fixture
    def device(self):
        device = FakePigpioDevice()
        device.set_position(2, -1.0)  # switch down
        return device

    @pytest.fixture
    def cfg(self, car_dir):
        return config(car_dir, USE_RC=True, DRIVE_LOOP_HZ=2)

    def drive(self, cfg, device, steps, recording=False):
        def receiver(**kwargs):
            return RCReceiver(device=device, **kwargs)

        def start_recording(parts):
            web = next(p for p in parts
                       if isinstance(p, LocalWebController))
            web.recording = recording
        patch = mock.patch('donkeycar.parts.controls.factory.RCReceiver',
                           receiver)
        with driving(CAR_FILE, cfg, steps, [patch],
                     on_start=start_recording) as (drivetrain, parts):
            return drivetrain.received, tub_records(parts)

    @staticmethod
    def move(device, steering, throttle):
        def run():
            device.set_position(0, steering)
            device.set_position(1, throttle)
        return run

    def test_forward_is_forward_at_full_value(self, cfg, device):
        received, _ = self.drive(cfg, device,
                                 [self.move(device, 0.25, 1.0)])
        assert received == [(0.25, 1.0)]

    def test_reverse_is_reverse(self, cfg, device):
        received, _ = self.drive(cfg, device,
                                 [self.move(device, -0.5, -0.5)])
        assert received == [(-0.5, -0.5)]

    def test_the_switch_erases_the_last_second_of_records(self, cfg, device):
        """ DRIVE_LOOP_HZ is 2, so a flip of the switch in the fourth pass
        erases that pass's record and the one before. """
        def flip():
            device.set_position(2, 1.0)
        steps = [self.move(device, 0.25 * i, 0.5) for i in (1, 2, 3)]
        _, records = self.drive(cfg, device, steps + [flip], recording=True)
        assert [angle for angle, _, _ in records] == [0.25, 0.5]


def test_the_web_page_alone_drives(car_dir):
    cfg = config(car_dir, USE_JOYSTICK_AS_DEFAULT=False)

    def steer(parts):
        web = next(p for p in parts if isinstance(p, LocalWebController))
        web.angle, web.throttle = 0.25, 0.4
    with driving(CAR_FILE, cfg, [lambda: None], on_start=steer) as (
            drivetrain, _):
        assert drivetrain.received == [(0.25, 0.4)]


class FakePilot:
    """ A pilot that always steers 0.3 and drives 0.4. """
    def load(self, model_path):
        self.loaded = model_path

    def run(self, image):
        return 0.3, 0.4


def test_the_pilot_drives_in_local_mode(car_dir):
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
    run_passes(vehicle, [lambda: None], on_start=autopilot)
    assert (vehicle.mem['steering'], vehicle.mem['throttle']) == (0.3, 0.8)
    assert not any(isinstance(e['part'], TubWriter) for e in vehicle.parts)


def test_calibrate_prints_the_three_channels(car_dir, capsys):
    cfg = config(car_dir)
    assert unwritten(cfg, CALIBRATE_FILE) == []
    device = FakePigpioDevice()
    device.set_position(0, 0.5)
    device.set_position(1, -0.25)
    device.set_position(2, 1.0)

    def receiver(**kwargs):
        return RCReceiver(device=device, **kwargs)
    with mock.patch('donkeycar.parts.controls.factory.RCReceiver', receiver):
        car = CarBuilder(cfg, CALIBRATE_FILE)
        assembly = car.build()
    assert car.loop_settings()['rate_hz'] == 10
    run_passes(assembly.vehicle, [lambda: None])
    assert capsys.readouterr().out.splitlines()[-1] == \
        'steering=+0.5000, throttle=-0.2500, wiper=+1.0000'
