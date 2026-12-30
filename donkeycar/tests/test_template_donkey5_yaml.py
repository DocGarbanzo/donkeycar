"""
Tests of the donkey5 car yaml files: the inputs no part writes for the
option combinations of each command, and the car built with fake hardware
driving its loop, from the RC signals to the pwm pulses and the tub.
"""
import pytest

from donkeycar.assembly.builder import load_car_file
from donkeycar.assembly.drive import parse_options
from donkeycar.tests.yaml_car_fakes import (  # noqa: F401 keep_log_level
    GYRO, HZ, IMAGE_VALUE, PILOT_ANGLE, PILOT_THROTTLE, POS, RC_CENTER, RC_MAX,
    RC_MIN, SPEED, VOLTAGE, RcSignals, add_model, fake_models, build,
    car_config, fake_hardware, keep_log_level, part, plan, run_loops,
    shut_down, template, unwritten)


@pytest.fixture
def signals(monkeypatch):
    rc = RcSignals()
    fake_hardware(monkeypatch, rc)
    fake_models(monkeypatch)
    return rc


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    # the pins of the central config, as in a car of donkey createcar
    return car_config(tmp_path, DRIVE_LOOP_HZ=HZ)


# --- inputs that no part writes ------------------------------------------

def test_rc_driving_leaves_the_pilot_keys_unwritten(cfg, signals):
    # user/mode starts at 0 in memory, for the estop, the tub and the LED
    assert unwritten(plan(cfg, 'donkey5.yaml')) == [
        ('tub_writer', 'pilot/angle'), ('tub_writer', 'pilot/throttle')]


def test_pid_driving_without_tub_never_wipes(cfg, signals):
    # the status LED shows wipes; without a tub there are none
    assert unwritten(plan(cfg, 'donkey5.yaml', pid=True, no_tub=True)) == [
        ('LEDStatusPi', 'user/wiper_triggered')]


def test_lap_pilot_reads_the_web_controller_sliders(cfg, signals):
    model = add_model(cfg, model_type='sq_mem_lap')
    assert unwritten(plan(cfg, 'donkey5.yaml', model=model)) == [
        ('LocalWebController', 'tub/num_records'),
        ('LEDStatusPi', 'user/wiper_triggered')]


def test_imu_pilot_without_camera_leaves_the_image_unwritten(cfg, signals):
    model = add_model(cfg, model_type='sq_imu', name='pilot_imu_1')
    assert unwritten(plan(cfg, 'donkey5.yaml', model=model, no_cam=True)) == [
        ('pilot', 'cam/image_array'), ('LEDStatusPi', 'user/wiper_triggered')]


def test_other_commands_write_all_their_inputs(cfg, signals):
    for car_file in ('donkey5_calibrate.yaml', 'donkey5_stream.yaml',
                     'donkey5_led.yaml', 'donkey5_pwm.yaml',
                     'donkey5_pulsein.yaml'):
        assert unwritten(plan(cfg, car_file)) == [], car_file


# --- driving the built car ------------------------------------------------

def test_rc_driving_reaches_the_pwm_and_the_tub(cfg, signals):
    signals.update({cfg.PICO_STEERING_RC_GPIO: RC_MAX,
                    cfg.PICO_THROTTLE_RC_GPIO: RC_MAX, cfg.CH3_RC_GPIO: RC_MIN})
    car = build(cfg, 'donkey5.yaml')
    run_loops(car, 5)
    assert part(car, 'PWMSteering').pulse == cfg.STEERING_RIGHT_PWM
    assert part(car, 'PWMThrottle').pulse == cfg.THROTTLE_FORWARD_PWM
    tub = part(car, 'tub_writer').tub
    records = list(tub)
    shut_down(car)
    assert len(records) == 5
    first = records[0]
    assert (first['user/angle'], first['user/throttle']) == (1.0, 1.0)
    assert (first['car/speed'], first['car/voltage']) == (SPEED, VOLTAGE)
    assert (first['car/pos'], first['car/gyro']) == (POS, GYRO)
    assert car.loop == {'rate_hz': HZ, 'max_loop_count': cfg.MAX_LOOPS}


def test_a_new_car_drives_and_reads_the_rc_receiver_on_the_pico(cfg,
                                                               signals):
    car = build(cfg, 'donkey5.yaml', no_cam=True)
    steering = part(car, 'PWMSteering').controller.pwm_pin
    throttle = part(car, 'PWMThrottle').controller.pwm_pin
    shut_down(car)
    assert (steering.pin_id, throttle.pin_id) == ('PICO.BCM.16',
                                                  'PICO.BCM.17')
    assert set(signals) == {'PICO.BCM.18', 'PICO.BCM.19', 'PICO.BCM.20'}


def test_rc_channel_3_wipes_the_last_second(cfg, signals):
    signals[cfg.CH3_RC_GPIO] = RC_MIN
    car = build(cfg, 'donkey5.yaml')
    run_loops(car, 30)
    signals[cfg.CH3_RC_GPIO] = RC_MAX
    run_loops(car, 1)
    tub = part(car, 'tub_writer').tub
    alive = len(tub)
    shut_down(car)
    assert alive == 31 - HZ
    assert car.vehicle.mem['user/wiper_triggered'] is True
    # the status LED blinks for user mode 0 and shows the wipe; the old
    # template wired it to keys nobody wrote, so it never showed a wipe
    assert part(car, 'LEDStatusPi').received[-1] == (0, False, True)


def test_full_brake_for_a_second_stops_the_car(cfg, signals):
    signals[cfg.PICO_THROTTLE_RC_GPIO] = RC_MIN
    car = build(cfg, 'donkey5.yaml', no_cam=True)
    run_loops(car, HZ - 1)
    assert not car.vehicle.mem['user/stop']
    run_loops(car, 1)
    assert car.vehicle.mem['user/stop']


def test_pilot_of_the_database_steers_with_its_transformations(cfg,
                                                               signals):
    model = add_model(cfg, 'sq_mem_lap', TRANSFORMATIONS=['CROP'],
                      ROI_CROP_TOP=20)
    signals[cfg.PICO_THROTTLE_RC_GPIO] = RC_MAX
    car = build(cfg, 'donkey5.yaml', model=model)
    run_loops(car, 3)
    pilot = part(car, 'pilot')
    image, lap_pct = pilot.model.received[-1]
    assert pilot.model_type == 'tflite_sq_mem_lap'
    # the crop of the training settings blacks out the top rows
    assert image[:20].max() == 0 and image[20:].min() == IMAGE_VALUE
    # the slider values of the web controller, sorted by slider name
    assert lap_pct == [1.0, 1.0, 1.0]
    # mode 0: pilot steering, user throttle
    assert car.vehicle.mem['user/mode'] == 0
    assert car.vehicle.mem['pilot/angle'] == PILOT_ANGLE
    assert car.vehicle.mem['final_throttle'] == 1.0
    assert 'tub_writer' not in [e['name'] for e in car.vehicle.parts]


def test_rc_channel_3_toggles_pilot_throttle_and_estop(cfg, signals):
    model = add_model(cfg, model_type='linear')
    signals.update({cfg.PICO_THROTTLE_RC_GPIO: RC_MAX, cfg.CH3_RC_GPIO: RC_MIN})
    car = build(cfg, 'donkey5.yaml', model=model, no_cam=True)
    mem = car.vehicle.mem
    run_loops(car, 2)
    signals[cfg.CH3_RC_GPIO] = RC_MAX
    run_loops(car, 1)
    assert mem['user/mode'] == 1
    assert mem['final_throttle'] == PILOT_THROTTLE * cfg.AI_THROTTLE_MULT
    signals[cfg.CH3_RC_GPIO] = RC_MIN
    run_loops(car, 1)
    assert mem['user/mode'] == 0
    assert mem['final_throttle'] == -0.75
    assert part(car, 'pilot').model.received[-1] == (None,)


def test_recording_with_the_pilot_wipes_two_seconds(cfg, signals):
    cfg.RECORD_DURING_AI = True
    model = add_model(cfg, model_type='linear')
    # channel 3 on in mode 0 asks for a clean; the wiper acts after its
    # default of 4 loops and deletes up to two seconds, here all 4 records
    signals[cfg.CH3_RC_GPIO] = RC_MAX
    car = build(cfg, 'donkey5.yaml', model=model)
    run_loops(car, 3)
    assert len(part(car, 'tub_writer').tub) == 3
    run_loops(car, 1)
    assert len(part(car, 'tub_writer').tub) == 0
    run_loops(car, 2 * HZ + 10)
    alive = len(part(car, 'tub_writer').tub)
    shut_down(car)
    assert alive == 2 * HZ + 10
    assert part(car, 'TubWiper')._num_records == 2 * HZ


@pytest.mark.parametrize('options, detectors, mode_writers', [
    ({}, ['ChangeDetector'], []),
    ({'no_tub': True}, [], []),
    ({'model': True}, ['ChangeDetector'], ['LatchedModeToggle']),
    ({'model': True, 'no_tub': True}, ['ChangeDetector'],
     ['LatchedModeToggle'])])
def test_one_change_detector_serves_the_toggle_and_the_wipe(
        cfg, signals, options, detectors, mode_writers):
    if options.get('model'):
        options = dict(options, model=add_model(cfg), no_cam=False)
    parts = plan(cfg, 'donkey5.yaml', **options).parts
    names = [p.name for p in parts]
    assert [n for n in names if n == 'ChangeDetector'] == detectors
    assert [n for n in names if n == 'LatchedModeToggle'] == mode_writers
    # the toggle and the wiper read the one change of channel 3
    readers = [p for p in parts if 'user/wiper_changed' in p.inputs]
    wipers = [n for n in names if n == 'TubWiper']
    assert len(readers) == len(mode_writers) + len(wipers)


def test_status_led_reads_the_user_mode_and_the_wipe(cfg, signals):
    led = part_plan(plan(cfg, 'donkey5.yaml'), 'LEDStatusPi')
    assert led.inputs == ['user/mode', 'car/lap_updated',
                          'user/wiper_triggered']
    car = build(cfg, 'donkey5.yaml', no_cam=True)
    # user/mode is in memory before the first loop
    assert car.vehicle.mem['user/mode'] == 0


def part_plan(car_plan, name):
    """ The planned part with a name. """
    return next(p for p in car_plan.parts if p.name == name)


def test_verbose_is_a_drive_option_of_the_car():
    # donkey drive adds --verbose to every car, none declares it
    path = template('donkey5.yaml')
    assert 'verbose' not in load_car_file(path).get('options', {})
    assert parse_options(path, [])['verbose'] is False
    assert parse_options(path, ['--verbose'])['verbose'] is True


# --- the other commands ---------------------------------------------------

def test_calibrate_prints_the_rc_values(cfg, signals, capsys):
    signals.update({cfg.PICO_STEERING_RC_GPIO: RC_MAX,
                    cfg.PICO_THROTTLE_RC_GPIO: RC_MIN, cfg.CH3_RC_GPIO: RC_MAX})
    car = build(cfg, 'donkey5_calibrate.yaml')
    run_loops(car, 1)
    assert capsys.readouterr().out.splitlines()[-1] == \
        'angle = +1.000, throttle = -1.000, ch_3 = +1.000'
    assert car.loop['rate_hz'] == 10


def test_stream_sends_the_camera_image(cfg, signals):
    car = build(cfg, 'donkey5_stream.yaml')
    run_loops(car, 1)
    assert part(car, 'WebFpv').img_arr[0, 0, 0] == IMAGE_VALUE
    assert car.loop['rate_hz'] == 20


def test_led_shows_the_test_signal(cfg, signals):
    car = build(cfg, 'donkey5_led.yaml')
    run_loops(car, 400)
    assert part(car, 'LEDStatusPi').received[-1] == (1, False, False)
    assert car.loop == {'rate_hz': 40, 'max_loop_count': 4000}


def test_pwm_sets_the_output_while_throttle_is_forward(cfg, signals):
    signals[cfg.PICO_THROTTLE_RC_GPIO] = RC_MAX
    car = build(cfg, 'donkey5_pwm.yaml')
    run_loops(car, 1)
    signals[cfg.PICO_THROTTLE_RC_GPIO] = RC_CENTER
    run_loops(car, 1)
    assert part(car, 'DigitalOutput').pin.states == [True, False]


def test_pulsein_outputs_the_rc_steering(cfg, signals):
    signals[cfg.PICO_STEERING_RC_GPIO] = RC_MIN
    car = build(cfg, 'donkey5_pulsein.yaml')
    run_loops(car, 1)
    assert part(car, 'PWMSteering').pulse == cfg.STEERING_LEFT_PWM
    assert car.vehicle.mem['car/speed'] == SPEED


def test_the_model_loader_reloads_the_model_of_the_pilot(cfg, signals):
    car = build(cfg, 'donkey5.yaml', model=add_model(cfg))
    pilot = part(car, 'pilot')
    shut_down(car)
    assert part(car, 'ModelLoader').remote_model is pilot.model


def test_building_a_car_leaves_the_transformations_of_cfg(cfg, signals):
    model = add_model(cfg, 'sq_mem_lap', TRANSFORMATIONS=['CROP'],
                      ROI_CROP_TOP=20)
    before = (list(cfg.TRANSFORMATIONS), cfg.ROI_CROP_TOP,
              list(cfg.POST_TRANSFORMATIONS))
    car = build(cfg, 'donkey5.yaml', model=model)
    run_loops(car, 1)
    assert (cfg.TRANSFORMATIONS, cfg.ROI_CROP_TOP,
            cfg.POST_TRANSFORMATIONS) == before
    assert before[0] != ['CROP']
    assert part(car, 'pilot').cfg.TRANSFORMATIONS == ['CROP']


@pytest.mark.parametrize('model_type, name, others', [
    ('linear', 'pilot_1', 0), ('sq_mem_lap', 'pilot_1', 1),
    ('sq_imu', 'pilot_imu_1', 1)])
def test_each_pilot_gets_the_inputs_of_its_model(cfg, signals, model_type,
                                                 name, others):
    model = add_model(cfg, model_type, name=name)
    car = build(cfg, 'donkey5.yaml', model=model)
    run_loops(car, 3)
    pilot = part(car, 'pilot')
    received = pilot.model.received[-1]
    assert len(received) == 1 + others
    if model_type == 'sq_imu':
        assert received[1] == car.vehicle.mem['car/imu']
    if model_type == 'sq_mem_lap':
        assert received[1] == car.vehicle.mem['lap_pct']

