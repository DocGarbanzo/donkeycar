"""
Tests of building cars from car yaml files: the part factory, the builder,
the loop analyzer, `donkey drive` and the central config.
"""
import logging
import os
import textwrap

import pytest

import donkeycar as dk
from donkeycar.assembly import factory
from donkeycar.assembly.analyzer import (
    DIRECT, INITIAL, NOT_WRITTEN, PREVIOUS_LOOP, SAME_LOOP, CarLoopAnalyzer,
    Link)
from donkeycar.assembly.builder import CarBuilder
from donkeycar.assembly import drive as drive_module
from donkeycar.assembly.drive import drive, parse_options
from donkeycar.config import CENTRAL_CONFIG
from donkeycar.config_migration import (migrate_car_config,
                                         rename_migrated_settings)
from donkeycar.management import base
from donkeycar.parts.transform import Lambda


class Adder:
    """ Adds its two inputs, None counting as 0. """
    def __init__(self, offset=0):
        self.offset = offset

    def run(self, a, b):
        return (a or 0) + (b or 0) + self.offset


class Holder:
    """ Keeps the object it is given, to check nested objects. """
    def __init__(self, item):
        self.item = item

    def run(self):
        return self.item


class EventWriter:
    """ Writes into memory directly, like the input controller events. """
    MEMORY_WRITES = ('/event/',)

    def __init__(self, memory):
        self.memory = memory

    def run(self):
        self.memory['/event/go'] = True


def write(path, text):
    with open(path, 'w') as f:
        f.write(textwrap.dedent(text))
    return str(path)


@pytest.fixture
def car_dir(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    write(tmp_path / 'myconfig.py', 'DRIVE_LOOP_HZ = 50\n')
    return tmp_path


@pytest.fixture
def cfg(car_dir):
    return dk.load_config(car_path=str(car_dir))


THIS = 'donkeycar.tests.test_car_builder'


def counter_car(car_dir):
    return write(car_dir / 'car.yaml', f"""
        options:
          loops: 3
          offset: 0
          double: false
        memory:
          start: 1
        loop:
          max_loop_count: = opt.loops
        parts:
          - type: {THIS}.Adder
            name: total
            inputs: [start, total]
            outputs: [total]
          - type: {THIS}.Adder
            name: shared
            arguments: {{offset: = opt.offset}}
            inputs: [total, start]
            outputs: [copy]
          - type: {THIS}.Adder
            name: doubler
            enable: opt.double
            inputs: [total, total]
            outputs: [doubled]
        """)


def test_factory_finds_classes_relative_to_parts():
    assert factory.resolve_type('transform.Lambda') is Lambda
    assert factory.resolve_type('donkeycar.parts.transform.Lambda') is Lambda


def test_factory_rejects_unknown_types():
    with pytest.raises(ValueError, match="Unknown part type 'NoSuchPart': "
                                         "not a dotted path"):
        factory.resolve_type('NoSuchPart')
    with pytest.raises(ValueError, match="has no 'NoSuchPart'"):
        factory.resolve_type('transform.NoSuchPart')
    with pytest.raises(ValueError, match="No module 'no_such_module'"):
        factory.resolve_type('no_such_module.Part')


def test_factory_reports_a_missing_dependency_of_a_module(tmp_path,
                                                          monkeypatch):
    write(tmp_path / 'needs_missing.py', 'import surely_not_installed_x\n')
    monkeypatch.syspath_prepend(str(tmp_path))
    with pytest.raises(ModuleNotFoundError, match='surely_not_installed_x'):
        factory.resolve_type('needs_missing.Part')


def test_an_expression_cannot_call_fn(car_dir, cfg):
    """ Car yaml files have no plan functions: every part type is a
    documented class or function in donkeycar.parts. """
    car = write(car_dir / 'car.yaml', f"""
        values:
          level: = fn.donkeycar_log_level()
        parts:
          - type: {THIS}.Adder
        """)
    with pytest.raises(ValueError, match="name 'fn' is not defined"):
        CarBuilder(cfg, car)


def test_car_runs_the_loop_of_the_yaml(car_dir, cfg):
    assembly = CarBuilder(cfg, counter_car(car_dir), {'offset': 10}).build()
    assert assembly.loop == {'rate_hz': 50, 'max_loop_count': 3}
    assembly.start()
    mem = assembly.vehicle.mem
    # total grows by start=1 in each of the three loops
    assert mem['total'] == 3
    assert mem['copy'] == 3 + 1 + 10
    assert 'doubled' not in mem.keys()


def test_enable_follows_the_options(car_dir, cfg):
    plan = CarBuilder(cfg, counter_car(car_dir), {'double': True}).plan()
    assert [p.name for p in plan.parts] == ['total', 'shared', 'doubler']


def test_unknown_options_and_keys_are_errors(car_dir, cfg):
    with pytest.raises(ValueError, match='Unknown options'):
        CarBuilder(cfg, counter_car(car_dir), {'nope': 1})
    car = write(car_dir / 'bad.yaml', """
        parts:
          - type: transform.Lambda
            input: [x]
        """)
    with pytest.raises(ValueError, match=r"unknown keys \['input'\]"):
        CarBuilder(cfg, car).plan()


def test_includes_parts_and_nested_objects(car_dir, cfg):
    os.mkdir(car_dir / 'common')
    write(car_dir / 'common' / 'adders.yaml', f"""
        parts:
          - type: {THIS}.Adder
            name: inner
            arguments: {{offset: 2}}
            inputs: [x, y]
            outputs: [sum]
          - type: {THIS}.Holder
            arguments:
              item: {{type: {THIS}.Adder, arguments: {{offset: 7}}}}
            outputs: [held]
          - type: {THIS}.Holder
            arguments: {{item: = part.inner}}
            outputs: [inner]
        """)
    car = write(car_dir / 'car.yaml', """
        parts:
          - include: common/adders.yaml
            enable: cfg.DRIVE_LOOP_HZ == 50
        """)
    assembly = CarBuilder(cfg, car).build()
    assembly.vehicle.update_parts()
    mem = assembly.vehicle.mem
    assert mem['held'].offset == 7
    assert mem['inner'].offset == 2
    assert assembly.plan.part_users() == {'inner': ['Holder#1']}


def test_a_part_is_made_after_the_parts_it_uses(car_dir, cfg):
    os.mkdir(car_dir / 'common')
    write(car_dir / 'common' / 'inner.yaml', f"""
        parts:
          - type: {THIS}.Adder
            name: inner
            arguments: {{offset: 2}}
            inputs: [x, y]
            outputs: [sum]
        """)
    # the first part of the car uses the part of the include, which comes
    # after it in the loop
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            name: outer
            arguments: {{item: = part.inner}}
            outputs: [held]
          - include: common/inner.yaml
        """)
    assembly = CarBuilder(cfg, car).build()
    plan = assembly.plan
    assert [p.name for p in plan.parts] == ['outer', 'inner']
    assert [p.name for p in plan.build_order()] == ['inner', 'outer']
    assembly.vehicle.update_parts()
    assert assembly.vehicle.mem['held'].offset == 2
    assert [p['name'] for p in assembly.vehicle.parts] == ['outer', 'inner']


def test_parts_that_use_each_other_are_errors(car_dir, cfg):
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            name: a
            arguments: {{item: = part.b}}
          - type: {THIS}.Holder
            name: b
            arguments: {{item: = part.a}}
        """)
    with pytest.raises(ValueError, match=r"parts that use each other: "
                                         r"\['a', 'b'\]"):
        CarBuilder(cfg, car).plan()


def test_a_part_using_a_disabled_part_is_an_error(car_dir, cfg):
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            name: a
            enable: false
            arguments: {{item: 1}}
          - type: {THIS}.Holder
            name: b
            arguments: {{item: = part.a}}
        """)
    with pytest.raises(ValueError, match=r"part b uses parts that are not "
                                         r"in the car.*\['a'\]"):
        CarBuilder(cfg, car).plan()


def test_conditional_list_items(car_dir, cfg):
    car = write(car_dir / 'car.yaml', f"""
        options:
          odom: false
        parts:
          - type: {THIS}.Holder
            arguments:
              item: &keys
                - a
                - !if [opt.odom, b, !if [true, c]]
            inputs: *keys
        """)
    assert CarBuilder(cfg, car).plan().parts[0].inputs == ['a']
    plan = CarBuilder(cfg, car, {'odom': True}).plan()
    assert plan.parts[0].inputs == ['a', 'b', 'c']


def test_inputs_from_an_expression_that_gives_a_list(car_dir, cfg):
    # a list inside inputs adds its keys, like a comma separated setting
    cfg.KEYS = 'k1,k2'
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            arguments: {{item: 1}}
            inputs:
              - = cfg.KEYS.split(',')
              - a
        """)
    assert CarBuilder(cfg, car).plan().parts[0].inputs == ['k1', 'k2', 'a']


def test_conditional_entries_of_a_mapping(car_dir, cfg):
    # the fields of a tub: an entry with !if is there only if it holds,
    # and the mapping as inputs gives its keys, in order
    car = write(car_dir / 'car.yaml', f"""
        options:
          odom: false
        parts:
          - type: {THIS}.Holder
            arguments:
              item: &fields
                cam/image_array: image_array
                !if [&odom opt.odom, enc/speed]: float
                user/angle: float
                !if [*odom, enc/dist]: float
            inputs: *fields
        """)
    plan = CarBuilder(cfg, car).plan()
    assert plan.parts[0].inputs == ['cam/image_array', 'user/angle']
    builder = CarBuilder(cfg, car, {'odom': True})
    assert builder.plan().parts[0].inputs == [
        'cam/image_array', 'enc/speed', 'user/angle', 'enc/dist']
    assert builder.build().vehicle.parts[0]['part'].item == {
        'cam/image_array': 'image_array', 'enc/speed': 'float',
        'user/angle': 'float', 'enc/dist': 'float'}


def test_values_are_derived_once_and_seen_everywhere(car_dir, cfg):
    car = write(car_dir / 'car.yaml', f"""
        options:
          kind: null
        values:
          kind: = opt.kind or 'plain'
          double_kind: = val.kind * 2
        parts:
          - type: {THIS}.Holder
            enable: val.kind == 'plain'
            arguments: {{item: = val.double_kind}}
            inputs: [= val.kind]
        """)
    plan = CarBuilder(cfg, car).plan()
    assert plan.parts[0].inputs == ['plain']
    assert CarBuilder(cfg, car, {'kind': 'x'}).plan().parts == []
    vehicle = CarBuilder(cfg, car).build().vehicle
    assert vehicle.parts[0]['part'].item == 'plainplain'


def test_inputs_must_be_memory_keys(car_dir, cfg):
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            arguments: {{item: 1}}
            inputs: [= 3]
        """)
    with pytest.raises(ValueError, match='memory keys are text, not 3'):
        CarBuilder(cfg, car).plan()


def test_include_cycles_are_errors(car_dir, cfg):
    car = write(car_dir / 'car.yaml', 'parts:\n  - include: car.yaml\n')
    with pytest.raises(ValueError, match='include cycle'):
        CarBuilder(cfg, car).plan()


def test_analyzer_finds_the_writer_of_each_input(car_dir, cfg):
    car = write(car_dir / 'car.yaml', f"""
        memory:
          start: 1
        parts:
          - type: {THIS}.EventWriter
            arguments: {{memory: = memory}}
          - type: {THIS}.Adder
            name: first
            inputs: [start, late]
            outputs: [early]
          - type: {THIS}.Adder
            name: second
            inputs: [early, missing]
            outputs: [late, unused]
            run_condition: /event/go
        """)
    analyzer = CarLoopAnalyzer(CarBuilder(cfg, car).plan())
    links = set(analyzer.links)
    assert Link(INITIAL, 'first', 'start', INITIAL) in links
    assert Link('second', 'first', 'late', PREVIOUS_LOOP) in links
    assert Link('first', 'second', 'early', SAME_LOOP) in links
    assert Link('EventWriter', 'second', '/event/go', DIRECT) in links
    assert analyzer.unwritten_inputs() == [
        Link(NOT_WRITTEN, 'second', 'missing', NOT_WRITTEN)]
    assert analyzer.unread_outputs() == [('second', 'unused')]
    report = analyzer.report()
    assert 'second: missing' in report and 'second: unused' in report


def test_analyzer_writes_a_pdf(car_dir, cfg):
    analyzer = CarLoopAnalyzer(CarBuilder(cfg, counter_car(car_dir)).plan())
    path = analyzer.write_pdf(str(car_dir / 'out' / 'loop.pdf'))
    with open(path, 'rb') as f:
        assert f.read(4) == b'%PDF'


def test_drive_options_take_the_type_of_their_default(car_dir):
    car = counter_car(car_dir)
    assert parse_options(car, []) == {'loops': 3, 'offset': 0,
                                      'double': False, 'verbose': False}
    assert parse_options(car, ['--loops', '5', '--double']) == {
        'loops': 5, 'offset': 0, 'double': True, 'verbose': False}
    assert parse_options(car, ['--verbose'])['verbose'] is True


def test_drive_runs_and_analyzes_the_car(car_dir, monkeypatch):
    # driving sets up logging for the whole process; not in a test run
    monkeypatch.setattr(drive_module, 'setup_logging', lambda path: None)
    car = counter_car(car_dir)
    loops, _ = drive(car, ['--loops', '2'])
    assert loops == 2
    pdf = drive(car, [], analyze_to=str(car_dir / 'loop.pdf'))
    assert os.path.exists(pdf)


@pytest.mark.parametrize('args, level', [
    ([], logging.WARNING), (['--verbose'], logging.DEBUG)])
def test_verbose_sets_the_donkeycar_logger_for_any_car(
        car_dir, monkeypatch, args, level):
    monkeypatch.setattr(drive_module, 'setup_logging', lambda path: None)
    logger = logging.getLogger('donkeycar')
    monkeypatch.setattr(logger, 'level', logging.WARNING)
    drive(counter_car(car_dir), ['--loops', '1'] + args)
    assert logger.level == level


def test_drive_logs_its_process_id(car_dir, monkeypatch, caplog):
    # the car screen of the UI reads it to stop the car
    monkeypatch.setattr(drive_module, 'setup_logging', lambda path: None)
    caplog.set_level('INFO', logger='donkeycar.assembly.drive')
    drive(counter_car(car_dir), ['--loops', '1'])
    assert f'PID: {os.getpid()}' in caplog.messages


def test_drive_refuses_a_car_with_its_own_config(car_dir):
    write(car_dir / 'config.py', 'DRIVE_LOOP_HZ = 20\n')
    with pytest.raises(RuntimeError, match='donkey update'):
        drive(counter_car(car_dir), [])


def test_central_config_follows_the_car_folder(car_dir, cfg):
    assert cfg.DRIVE_LOOP_HZ == 50
    assert cfg.CAR_PATH == str(car_dir)
    assert cfg.DATA_PATH == os.path.join(str(car_dir), 'data')


def test_central_config_has_the_renamed_settings():
    central = dk.config.Config()
    central.from_pyfile(CENTRAL_CONFIG, preset={'CAR_PATH': '/car'})
    # path_follow keeps PID_*; cv_control and donkey5 have their own names
    assert central.PID_P == -0.5
    assert central.CV_PID_P == -0.01
    assert central.SPEED_PID_P == 0.05
    assert central.CV_THROTTLE_STEP == 0.05
    assert central.THROTTLE_STEP == 0.01
    # donkey5 drives and reads the RC receiver through the Pico; the
    # other cars use PCA9685 channels and pigpio pins
    assert (central.PICO_STEERING_GPIO, central.PICO_THROTTLE_GPIO,
            central.PICO_STEERING_RC_GPIO, central.PICO_THROTTLE_RC_GPIO) \
        == ('PICO.BCM.16', 'PICO.BCM.17', 'PICO.BCM.18', 'PICO.BCM.19')
    assert (central.STEERING_CHANNEL, central.STEERING_RC_GPIO) == (1, 26)


def test_migration_moves_differing_settings(car_dir):
    write(car_dir / 'config.py', """
        import os
        CAR_PATH = os.path.dirname(os.path.realpath(__file__))
        DATA_PATH = os.path.join(CAR_PATH, 'data')
        DRIVE_LOOP_HZ = 30
        # a camera comment
        IMAGE_W = 224
        IMAGE_H = 144
        CAMERA_FRAMERATE = DRIVE_LOOP_HZ
        def triple(x):
            return 3 * x
        FIELD_AGGREGATIONS = [{'output_key': 'x', 'transform': triple}]
        """)
    legacy = dk.load_config(str(car_dir / 'config.py'))
    assert migrate_car_config(str(car_dir)) == str(car_dir / 'myconfig.py')
    assert not os.path.exists(car_dir / 'config.py')
    assert os.path.exists(car_dir / 'config.py.bak')
    migrated = dk.load_config(car_path=str(car_dir))
    # myconfig.py wins over config.py, as it did before
    assert migrated.DRIVE_LOOP_HZ == legacy.DRIVE_LOOP_HZ == 50
    assert migrated.IMAGE_W == 224 and migrated.IMAGE_H == 144
    # moved as the value it had in config.py, not following myconfig.py
    assert migrated.CAMERA_FRAMERATE == 30
    assert migrated.FIELD_AGGREGATIONS[0]['transform'](2) == 6
    assert migrated.DATA_PATH == os.path.join(str(car_dir), 'data')
    with open(car_dir / 'myconfig.py') as f:
        text = f.read()
    assert '# a camera comment\nIMAGE_W = 224' in text
    assert 'CAMERA_FRAMERATE = 30' in text
    assert 'IMAGE_H' not in text  # same value as the central config


def migrated_config(car_dir, config, myconfig=''):
    """ The config of a car after migrating its config.py, and the text
    of its myconfig.py. """
    write(car_dir / 'myconfig.py', myconfig)
    write(car_dir / 'config.py', config)
    migrate_car_config(str(car_dir))
    with open(car_dir / 'myconfig.py') as f:
        text = f.read()
    return dk.load_config(car_path=str(car_dir)), text


def test_migration_renames_the_settings_of_a_cv_control_car(car_dir):
    central = dk.load_config(car_path=str(car_dir))
    # SCAN_Y and TARGET_PIXEL make it a cv_control config
    migrated, text = migrated_config(car_dir, """
        SCAN_Y = 100
        TARGET_PIXEL = None
        PID_P = -0.02
        PID_D = -0.0001
        PID_P_DELTA = 0.007
        THROTTLE_STEP = 0.07
        """)
    assert (migrated.CV_PID_P, migrated.CV_PID_P_DELTA) == (-0.02, 0.007)
    assert migrated.CV_THROTTLE_STEP == 0.07
    # the path_follow settings of the same names keep their defaults
    assert (migrated.PID_P, migrated.PID_P_DELTA) == \
        (central.PID_P, central.PID_P_DELTA)
    assert migrated.THROTTLE_STEP == central.THROTTLE_STEP
    # PID_D equals the cv_control default, so it is not moved
    assert 'PID_D' not in text and 'CV_PID_P = -0.02' in text


def test_migration_renames_the_speed_pid_of_a_donkey5_car(car_dir):
    central = dk.load_config(car_path=str(car_dir))
    migrated, text = migrated_config(car_dir, """
        ODOMETER_GPIO = "PICO.BCM.2"
        PID_P = 0.07
        def gain():
            return 0.002
        PID_D = gain
        """, myconfig='PID_I = 0.4\n')
    assert migrated.SPEED_PID_P == 0.07
    # a value that is no literal keeps its source, under both names
    assert migrated.SPEED_PID_D() == 0.002
    # myconfig.py set the old name; it now sets the new one too
    assert migrated.SPEED_PID_I == 0.4
    assert migrated.PID_P == central.PID_P
    assert 'SPEED_PID_I = PID_I' in text


def test_migration_renames_pid_d_delta_and_the_i_gain_of_cv_control(car_dir):
    migrated, text = migrated_config(car_dir, """
        SCAN_Y = 100
        TARGET_PIXEL = None
        PID_D_DELTA = 0.00123
        PID_I = 0.0042
        """)
    assert migrated.CV_PID_D_DELTA == 0.00123
    assert migrated.CV_PID_I == 0.0042
    assert 'SPEED_' not in text


def test_migration_renames_the_speed_pid_of_a_lap_timer_car(car_dir):
    # LAP_TIMER_GPIO alone marks a donkey3 config
    migrated, text = migrated_config(car_dir, """
        LAP_TIMER_GPIO = "PICO.BCM.3"
        PID_I = 0.33
        """)
    assert migrated.SPEED_PID_I == 0.33
    assert 'CV_' not in text


def test_migration_keeps_the_pid_of_a_path_follow_car(car_dir):
    migrated, text = migrated_config(car_dir, "PID_P = -0.7\n")
    assert migrated.PID_P == -0.7
    assert 'CV_' not in text and 'SPEED_' not in text


def test_migration_keeps_data_and_models_paths_outside_the_car(car_dir):
    migrated, text = migrated_config(car_dir, """
        import os
        CAR_PATH = PACKAGE_PATH = os.path.dirname(os.path.realpath(__file__))
        DATA_PATH = '/media/usb/data'
        MODELS_PATH = os.path.join(CAR_PATH, 'models')
        """)
    assert migrated.DATA_PATH == '/media/usb/data'
    # the models path is the default one of the car, so it is not moved
    assert migrated.MODELS_PATH == os.path.join(str(car_dir), 'models')
    assert 'MODELS_PATH' not in text and 'CAR_PATH' not in text


def test_migration_keeps_a_setting_set_in_an_if_block(car_dir):
    migrated, text = migrated_config(car_dir, """
        import os
        if os.path.sep:
            IMAGE_W = 224
        """)
    assert migrated.IMAGE_W == 224
    assert 'IMAGE_W = 224' in text


def test_migration_refuses_a_setting_it_cannot_move(car_dir):
    # a setting with no top level statement and no literal value
    config = write(car_dir / 'config.py', """
        if True:
            def triple(x):
                return 3 * x
            FIELD_AGGREGATIONS = [{'output_key': 'x', 'transform': triple}]
        """)
    with pytest.raises(ValueError, match='FIELD_AGGREGATIONS'):
        migrate_car_config(str(car_dir))
    # nothing changed
    assert os.path.exists(config)
    assert not os.path.exists(config + '.bak')


def test_migration_keeps_a_personal_setting_of_a_statement_of_two(car_dir):
    migrated, text = migrated_config(car_dir, "IMAGE_W = IMAGE_H = 192\n",
                                     myconfig='IMAGE_W = 160\n')
    assert (migrated.IMAGE_W, migrated.IMAGE_H) == (160, 192)


def test_migration_refuses_to_set_a_personal_setting_again(car_dir):
    # the source of a value that is no literal also sets TRANSFORM_A,
    # which myconfig.py sets
    write(car_dir / 'myconfig.py', 'TRANSFORM_A = None\n')
    config = write(car_dir / 'config.py', """
        def triple(x):
            return 3 * x
        TRANSFORM_A = TRANSFORM_B = triple
        """)
    with pytest.raises(ValueError, match='TRANSFORM_A'):
        migrate_car_config(str(car_dir))
    assert os.path.exists(config)


def test_migration_renames_the_pico_pins_of_a_donkey5_car(car_dir):
    central = dk.load_config(car_path=str(car_dir))
    # CH3_RC_GPIO and BATTERY_GPIO mark a donkey5 config
    migrated, text = migrated_config(car_dir, """
        CH3_RC_GPIO = "PICO.BCM.20"
        STEERING_CHANNEL = "PICO.BCM.6"
        THROTTLE_CHANNEL = "PICO.BCM.7"
        STEERING_RC_GPIO = "PICO.BCM.8"
        THROTTLE_RC_GPIO = "PICO.BCM.9"
        """)
    assert (migrated.PICO_STEERING_GPIO, migrated.PICO_THROTTLE_GPIO,
            migrated.PICO_STEERING_RC_GPIO, migrated.PICO_THROTTLE_RC_GPIO) \
        == ('PICO.BCM.6', 'PICO.BCM.7', 'PICO.BCM.8', 'PICO.BCM.9')
    # the PCA9685 channels and pigpio pins of the other cars stay
    assert (migrated.STEERING_CHANNEL, migrated.STEERING_RC_GPIO) == \
        (central.STEERING_CHANNEL, central.STEERING_RC_GPIO)


def test_update_renames_the_settings_of_a_car_migrated_before(car_dir):
    # a donkey5 car migrated before the renames: its tuned PID_P stayed
    # in myconfig.py, and config.py.bak shows the kind of car
    write(car_dir / 'config.py.bak', 'ODOMETER_GPIO = "PICO.BCM.2"\n')
    write(car_dir / 'myconfig.py', 'PID_P = 0.08\nSPEED_PID_I = 0.5\n'
                                   'PID_I = 0.4\n')
    assert migrate_car_config(str(car_dir)) is None
    assert rename_migrated_settings(str(car_dir)) == \
        str(car_dir / 'myconfig.py')
    migrated = dk.load_config(car_path=str(car_dir))
    assert migrated.SPEED_PID_P == 0.08
    # the new name myconfig.py sets itself wins
    assert migrated.SPEED_PID_I == 0.5
    # a second update has nothing left to rename
    assert rename_migrated_settings(str(car_dir)) is None


def test_update_renames_nothing_without_a_backup(car_dir):
    write(car_dir / 'myconfig.py', 'PID_P = 0.08\n')
    assert rename_migrated_settings(str(car_dir)) is None


def test_migration_does_nothing_without_config(car_dir):
    assert migrate_car_config(str(car_dir)) is None


@pytest.fixture
def templates(tmp_path, monkeypatch):
    """ A templates folder with one car yaml template, 'mini'. """
    folder = tmp_path / 'templates'
    folder.mkdir()
    write(folder / 'mini.yaml', 'options:\n  loops: 2\nparts: []\n')
    write(folder / 'myconfig.py', '# my settings\n')
    monkeypatch.setattr(base, 'TEMPLATES_PATH', str(folder))
    return folder


def test_createcar_makes_a_car_without_config(templates, tmp_path):
    car = tmp_path / 'car'
    base.CreateCar().create_car(str(car), template='mini')
    with open(car / 'car.yaml') as f, open(templates / 'mini.yaml') as g:
        assert f.read() == g.read()
    assert not os.path.exists(car / 'config.py')
    assert not os.path.exists(car / 'manage.py')
    with open(car / 'myconfig.py') as f:
        lines = f.read().splitlines()
    # the template first, then the central config commented out
    assert lines[0] == '# my settings'
    assert '# DRIVE_LOOP_HZ = 40' in lines
    assert not any(line.startswith('# """') for line in lines)


def test_central_config_has_the_donkey5_calibration():
    # the calibrated pulses of the donkey5 car, so a new donkey5 car drives
    # without pulses in its myconfig.py
    central = dk.config.Config()
    central.from_pyfile(CENTRAL_CONFIG, preset={'CAR_PATH': '/car'})
    assert (central.STEERING_LEFT_PWM, central.STEERING_RIGHT_PWM) == \
        (220, 500)
    assert (central.THROTTLE_FORWARD_PWM, central.THROTTLE_STOPPED_PWM,
            central.THROTTLE_REVERSE_PWM) == (460, 370, 280)
    assert central.MAX_SPEED == 4.4


def test_the_myconfig_template_sets_no_setting():
    # the defaults of all cars are in the central config; the template of
    # myconfig.py is only its header
    from donkeycar.config_migration import load_file, settings
    template = os.path.join(dk.config.TEMPLATES_PATH, 'myconfig.py')
    assert settings(load_file(template)) == {}


def test_createcar_checks_the_template_first(templates, tmp_path):
    with pytest.raises(ValueError, match='No car template nope'):
        base.CreateCar().create_car(str(tmp_path / 'car'), template='nope')
    assert not os.path.exists(tmp_path / 'car')


def test_update_moves_the_config_and_copies_the_template(templates,
                                                         car_dir):
    write(car_dir / 'config.py', 'DRIVE_LOOP_HZ = 20\nIMAGE_W = 224\n')
    base.UpdateCar().run(['--template', 'mini'])
    assert not os.path.exists(car_dir / 'config.py')
    assert os.path.exists(car_dir / 'car.yaml')
    cfg = dk.load_config(car_path=str(car_dir))
    assert cfg.IMAGE_W == 224 and cfg.DRIVE_LOOP_HZ == 50


def test_drive_command_lists_the_car_options(car_dir, capsys):
    car = counter_car(car_dir)
    with pytest.raises(SystemExit):
        base.Drive().run(['--template', car, '--help'])
    out = capsys.readouterr().out
    assert '--loops' in out and '--double' in out


def test_drive_command_analyzes_to_the_default_pdf(car_dir):
    car = counter_car(car_dir)
    base.Drive().run(['--template', car, '--analyze', '--loops', '1'])
    assert os.path.exists(car_dir / 'car_loop.pdf')


def test_option_names_must_be_text(car_dir, cfg):
    car = write(car_dir / 'car.yaml', 'options:\n  on: 1\n')
    with pytest.raises(ValueError, match='option names must be text'):
        CarBuilder(cfg, car)


def test_createcar_copies_the_command_files(templates, tmp_path):
    write(templates / 'mini_calibrate.yaml', '# calibrate\nparts: []\n')
    write(templates / 'mini_extra.yaml', '# extra\nparts: []\n')
    # a template whose name only starts like another one stays a template
    write(templates / 'minimal.yaml', 'parts: []\n')
    assert base.car_templates() == ['mini', 'minimal']
    assert base.command_files('mini') == {'calibrate': 'mini_calibrate',
                                          'extra': 'mini_extra'}
    car = tmp_path / 'car'
    base.CreateCar().create_car(str(car), template='mini')
    assert sorted(os.listdir(car)) == [
        'batch_train.sh', 'calibrate.yaml', 'car.yaml', 'data', 'extra.yaml',
        'logs', 'models', 'myconfig.py']
    with open(car / 'calibrate.yaml') as f:
        assert f.readline() == '# calibrate\n'
    with open(car / 'car.yaml') as f:
        assert f.read() == 'options:\n  loops: 2\nparts: []\n'
