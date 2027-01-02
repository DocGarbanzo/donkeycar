"""
Tests of the car yaml code paths that test_car_builder.py leaves out: the
analyzer report and direct memory reads, yaml errors, loop and option
defaults, config loading, car folder creation for Python templates and the
vehicle profiler names.
"""
import argparse
import logging
import os
import sys
import types

import pytest

import donkeycar as dk
from donkeycar import config as config_module
from donkeycar.assembly.analyzer import (
    DIRECT, INITIAL, NOT_WRITTEN, PREVIOUS_LOOP, SAME_LOOP, CarLoopAnalyzer,
    Link)
from donkeycar.assembly.builder import LOOKUP_NAMES, CarBuilder
from donkeycar.assembly.drive import option_type, parse_bool, parse_options
from donkeycar.config import CENTRAL_CONFIG
from donkeycar.management import base
from donkeycar.tests.test_car_builder import (  # noqa: F401 (fixtures)
    THIS, Adder, car_dir, cfg, counter_car, templates, write)
from donkeycar.vehicle import Vehicle

# the central config values the loop settings default to
CENTRAL_LOOP_HZ = 40
CENTRAL_MAX_LOOPS = None
# profiler: the first and last timing of a part are dropped, so the report
# needs at least this many loops to show a part
PROFILED_LOOPS = 3
# the personal config of the config loading tests
PERSONAL_HZ = 33
LEGACY_HZ = 77
LEGACY_IMAGE_W = 99
# key prefix that PublicReader reads directly
PUBLIC = '/pub/'
GAPS = 'donkeycar.tests.test_car_builder_gaps'


class PublicReader:
    """ Reads every key under /pub/ directly from memory. """
    MEMORY_READS = (PUBLIC,)

    def run(self):
        return None


class Plain:
    def run(self):
        return None


class Named:
    """ A part whose class takes a name, like the RC receivers. """
    def __init__(self, gpio=0, name=''):
        self.name = name

    def run(self):
        return None


def built_parts(cfg, car_dir, text):
    """ The parts of a car built from the yaml text, by name. """
    car = write(car_dir / 'car.yaml', text)
    vehicle = CarBuilder(cfg, car).build().vehicle
    return {entry['name']: entry['part'] for entry in vehicle.parts}


def test_a_part_whose_class_takes_a_name_gets_its_part_name(cfg, car_dir):
    parts = built_parts(cfg, car_dir, f"""
        parts:
          - type: {GAPS}.Named
            name: rc_steering
            arguments: {{gpio: 3}}
          - type: {GAPS}.Named
            name: rc_throttle
            arguments: {{name: throttle}}
          - type: {GAPS}.Named
          - type: {THIS}.Adder
            name: adder
        """)
    assert parts['rc_steering'].name == 'rc_steering'
    # a name the arguments give wins over the part name
    assert parts['rc_throttle'].name == 'throttle'
    # a part without a name key keeps the default of its class
    assert parts['Named'].name == ''
    # a class without a name argument gets none
    assert not hasattr(parts['adder'], 'name')


def plan_of(cfg, car_dir, text, options=None):
    car = write(car_dir / 'car.yaml', text)
    return CarBuilder(cfg, car, options).plan()


def test_memory_values_are_resolved_like_arguments(cfg, car_dir):
    # a run condition key set from a config setting gets its value, not
    # the text of the lookup
    cfg.RECORD_DURING_AI = False
    plan = plan_of(cfg, car_dir, f"""
        options:
          start: 2
        memory:
          recording: cfg.RECORD_DURING_AI
          count: = opt.start + 1
          user/mode: user
        parts:
          - type: {THIS}.Adder
            inputs: [count, count]
            outputs: [total]
        """)
    assert plan.initial_memory == {'recording': False, 'count': 3,
                                   'user/mode': 'user'}


def error_of(cfg, car_dir, text, options=None):
    with pytest.raises(ValueError) as info:
        plan_of(cfg, car_dir, text, options)
    return str(info.value)


def test_a_value_that_uses_a_lookup_needs_the_expression_sign(cfg, car_dir):
    # without '=' the expression would silently stay text
    message = error_of(cfg, car_dir, """
        memory:
          keys: (opt.meta.split(',') if opt.meta else []) + cfg.METADATA
        parts: []
        """)
    assert 'does not start with "="' in message
    assert "= (opt.meta.split(',')" in message


def test_an_argument_without_the_expression_sign_stops_the_plan(cfg,
                                                                car_dir):
    # found by the plan, so by --analyze too, before any part is made
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            arguments:
              item: {{nested: [2 * cfg.DRIVE_LOOP_HZ]}}
        """)
    assert '"2 * cfg.DRIVE_LOOP_HZ" uses a lookup' in message
    # a negative value, as the templates write it with '='
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            arguments: {{item: -cfg.DRIVE_LOOP_HZ}}
        """)
    assert '"-cfg.DRIVE_LOOP_HZ" uses a lookup' in message


def test_text_without_a_lookup_and_enable_need_no_sign(cfg, car_dir):
    # paths and URLs with a lookup name in them stay text
    texts = ['TRANSFORMATIONS', 'data/val.csv', '~/models/part.tflite',
             '/var/log/memory.log', 'http://part.local:8080',
             'my-part.tflite']
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            enable: cfg.DRIVE_LOOP_HZ > 0 and cfg.DRIVE_LOOP_HZ < 1000
            arguments:
              item:
                - !if [cfg.DRIVE_LOOP_HZ > 0, {', '.join(texts)}]
            inputs:
              - !if [cfg.DRIVE_LOOP_HZ > 0, a]
        """)
    builder = CarBuilder(cfg, car)
    plan = builder.plan()
    assert plan.parts[0].inputs == ['a']
    assert builder.build().vehicle.parts[0]['part'].item == texts
    assert set(builder.names) == set(LOOKUP_NAMES)


def test_analyzer_links_outputs_to_parts_that_read_memory(cfg, car_dir):
    plan = plan_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            name: sensor
            outputs: [/pub/speed, other]
          - type: {THIS}.Adder
            name: sensor2
            outputs: [/pub/gyro]
          - type: {GAPS}.PublicReader
            name: reader
        """)
    analyzer = CarLoopAnalyzer(plan)
    assert set(analyzer.links) == {
        Link('sensor', 'reader', '/pub/speed', DIRECT),
        Link('sensor2', 'reader', '/pub/gyro', DIRECT)}
    # read directly, so not unread; 'other' is read by nobody
    assert analyzer.unread_outputs() == [('sensor', 'other')]
    assert analyzer.unwritten_inputs() == []


def test_analyzer_report_text(cfg, car_dir):
    plan = plan_of(cfg, car_dir, f"""
        memory:
          start: 1
        parts:
          - type: {THIS}.Adder
            name: first
            inputs: [start, late]
            outputs: [early]
          - type: {THIS}.Adder
            name: shared
            inputs: [early, missing]
            outputs: [late, unused]
          - type: {THIS}.Holder
            name: user
            arguments: {{item: = part.shared}}
        """)
    expected = '\n'.join([
        f'Car loop of {plan.car_file}: 3 parts',
        '  0 first',
        '      <- start from initial memory (initial memory)',
        '      <- late from shared (previous loop)',
        '  1 shared',
        '      <- early from first (same loop)',
        '      <- missing from not written (not written)',
        '  2 user',
        'Inputs that no part writes:',
        '    shared: missing',
        'Outputs that no part reads:',
        '    shared: unused',
        'Parts that other parts get as an argument:',
        '    shared: user'])
    assert CarLoopAnalyzer(plan).report() == expected


def test_analyzer_report_of_a_clean_car_says_none(cfg, car_dir):
    plan = plan_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            outputs: [x]
          - type: {THIS}.Adder
            name: second
            inputs: [x]
            outputs: [x]
        """)
    lines = CarLoopAnalyzer(plan).report().splitlines()
    assert lines[-6:] == ['Inputs that no part writes:', '    none',
                          'Outputs that no part reads:',
                          '    second: x',
                          'Parts that other parts get as an argument:',
                          '    none']


def test_analyzer_reads_the_run_condition_as_an_input(cfg, car_dir):
    plan = plan_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            name: late_reader
            run_condition: flag
          - type: {THIS}.Adder
            name: setter
            outputs: [flag]
        """)
    analyzer = CarLoopAnalyzer(plan)
    assert analyzer.links == [
        Link('setter', 'late_reader', 'flag', PREVIOUS_LOOP)]


def test_analyzer_links_user_stop_to_the_vehicle(cfg, car_dir):
    plan = plan_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            name: stopper
            outputs: [user/stop]
        """)
    assert CarLoopAnalyzer(plan).links == [
        Link('stopper', 'vehicle', 'user/stop', SAME_LOOP)]


def test_parts_of_the_same_type_get_unique_names(cfg, car_dir):
    plan = plan_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
          - type: {THIS}.Adder
          - type: {THIS}.Adder
            name: Adder
        """)
    assert [p.name for p in plan.parts] == ['Adder', 'Adder#1', 'Adder#2']


USES_ERROR = 'uses parts that are not in the car, not enabled or not named'


def test_a_part_using_an_unknown_part_is_an_error(cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            name: user
            arguments: {{item: = part.nope}}
        """)
    assert f"part user {USES_ERROR} uniquely: ['nope']" in message


def test_a_part_using_a_disabled_part_is_an_error(cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            name: pid
            enable: false
          - type: {THIS}.Holder
            name: user
            arguments: {{item: = part.pid}}
        """)
    assert f"part user {USES_ERROR} uniquely: ['pid']" in message


def test_a_part_using_a_part_name_given_twice_is_an_error(cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            name: pid
          - type: {THIS}.Adder
            name: pid
          - type: {THIS}.Holder
            name: user
            arguments: {{item: = part.pid}}
        """)
    assert f"part user {USES_ERROR} uniquely: ['pid']" in message


def test_a_part_using_a_name_an_unnamed_part_took_first_is_an_error(
        cfg, car_dir):
    # the unnamed Adder is called pid in the loop, the named one pid#1, so
    # part.pid would get the wrong part
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.pid
          - type: {THIS}.Adder
            name: pid
          - type: {THIS}.Holder
            name: user
            arguments: {{item: part.pid}}
        """)
    assert f"part user {USES_ERROR} uniquely: ['pid']" in message


@pytest.mark.parametrize('entry, expected', [
    ('name: x', "a part needs a 'type'"),
    ('resource: r', "unknown keys ['resource']")])
def test_a_part_needs_a_type_and_has_no_resource(cfg, car_dir, entry,
                                                 expected):
    message = error_of(cfg, car_dir, f'parts:\n  - {entry}\n')
    assert expected in message


def test_a_car_file_has_no_resources_block(cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        resources:
          - name: r
            type: {THIS}.Adder
        """)
    assert "unknown keys ['resources']" in message


@pytest.mark.parametrize('item', ['!if [true]', '!if cfg.HAVE_ODOM'])
def test_if_needs_a_condition_and_items(cfg, car_dir, item):
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            inputs: [{item}]
        """)
    assert 'needs a list of a condition and at least one item' in message


def test_the_old_conditional_item_tells_how_to_write_it_now(cfg, car_dir):
    # a car folder with a car.yaml copied before !if gets told what to do
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            inputs: [{{enable: true, items: [a]}}]
        """)
    assert 'is now written !if [condition, item, ...]' in message
    assert 'donkey update --template' in message
    # in the arguments too, where its condition is a lookup
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            arguments:
              item: [{{enable: cfg.HAVE_ODOM and cfg.X, items: [a]}}]
        """)
    assert 'is now written !if [condition, item, ...]' in message


def test_a_mapping_key_with_if_has_one_key(cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            arguments:
              item:
                !if [true, a, b]: int
        """)
    assert 'the !if of a mapping key needs one key' in message


def test_if_on_a_mapping_value_tells_to_put_it_on_the_key(cfg, car_dir):
    # a !if on the value would read as a value that is there or not; it
    # decides about the whole entry, so it goes on the key
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            arguments:
              item:
                enc/speed: !if [cfg.HAVE_ODOM, float]
        """)
    assert 'write the !if on the key' in message
    assert message.endswith('!if [cfg.HAVE_ODOM, enc/speed]')


def test_a_key_twice_in_a_mapping_is_an_error(cfg, car_dir):
    # yaml keeps only the last of two equal keys, so a tub field written
    # twice with two conditions would lose the first
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            arguments:
              item:
                !if [cfg.USE_LIDAR, lidar/dist_array]: nparray
                !if [cfg.DONKEY_GYM, lidar/dist_array]: nparray
        """)
    assert "the key 'lidar/dist_array' twice" in message


def test_if_in_the_values_memory_and_loop_blocks(cfg, car_dir):
    cfg.DRIVE_LOOP_HZ = 20
    car = write(car_dir / 'car.yaml', f"""
        values:
          !if [false, fast]: 1
          !if [true, slow]: 2
        memory:
          !if [true, recording]: false
          !if [false, user/mode]: user
        loop:
          !if [false, rate_hz]: 100
        parts:
          - type: {THIS}.Holder
            arguments:
              item: = hasattr(val, 'fast')
        """)
    builder = CarBuilder(cfg, car)
    assert builder.val.slow == 2
    assert builder.plan().initial_memory == {'recording': False}
    assert builder.loop_settings()['rate_hz'] == 20
    assert builder.build().vehicle.parts[0]['part'].item is False


@pytest.mark.parametrize('keys', [
    ['!if [true, threaded]: true'],
    ['!if [true, threaded]: true', '!if [true, name]: x'],
    ['!if [true, threaded]: true', 'typo: 1']])
def test_a_part_entry_has_no_if_keys(cfg, car_dir, keys):
    # a part is conditional by its enable key; two !if keys or a !if key
    # and a typo must give the message too, not an error of sorting
    lines = '\n'.join(f'            {key}' for key in keys)
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
{lines}
        """)
    assert "a !if cannot be on the key 'threaded' here" in message


@pytest.mark.parametrize('type_key, arguments_key', [
    ('type', '!if [true, arguments]'), ('!if [true, type]', 'arguments')])
def test_a_nested_object_has_no_if_keys(cfg, car_dir, type_key,
                                        arguments_key):
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            arguments:
              item:
                {type_key}: {THIS}.Holder
                {arguments_key}: {{item: 1}}
        """)
    # the plan finds it, so --analyze does too
    with pytest.raises(ValueError, match="a !if cannot be on the key"):
        CarBuilder(cfg, car).plan()


def test_a_part_entry_value_cannot_be_an_if(cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Adder
            threaded: !if [true, true]
        """)
    assert 'in a list or on the key of a mapping entry' in message


def test_an_option_cannot_be_conditional(cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        options:
          !if [true, js]: false
        parts: []
        """)
    assert 'an option cannot be conditional' in message


def test_a_mapping_key_is_never_resolved(cfg, car_dir):
    # a lookup as key would stay text, so it is refused; the plan finds it
    message = error_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            arguments:
              item: {{val.key: float}}
        """)
    assert "the key 'val.key' of a mapping is not resolved" in message


def test_the_old_conditional_as_a_part_entry_tells_how_to_write_it_now(
        cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        parts:
          - {{enable: true, items: [a]}}
        """)
    assert 'is now written !if [condition, item, ...]' in message


def test_a_part_entry_cannot_be_an_if(cfg, car_dir):
    message = error_of(cfg, car_dir, f"""
        parts:
          - !if [true, {{type: {THIS}.Adder}}]
        """)
    assert 'use its enable key' in message


def test_a_dictionary_argument_adds_no_inputs(cfg, car_dir):
    plan = plan_of(cfg, car_dir, f"""
        parts:
          - type: {THIS}.Holder
            arguments: {{item: {{a: 1}}}}
        """)
    assert plan.parts[0].inputs == []


def test_failing_expressions_name_the_file_and_the_expression(cfg, car_dir):
    text = f"""
        parts:
          - type: {THIS}.Adder
            enable: cfg.NO_SUCH_SETTING
        """
    car = write(car_dir / 'car.yaml', text)
    with pytest.raises(ValueError) as info:
        CarBuilder(cfg, car).plan()
    message = str(info.value)
    assert message.startswith(f'{car}: cannot evaluate '
                              f"'cfg.NO_SUCH_SETTING': ")
    assert 'NO_SUCH_SETTING' in message
    syntax = write(car_dir / 'syntax.yaml', f"""
        parts:
          - type: {THIS}.Adder
            inputs: [= 1 +]
        """)
    with pytest.raises(ValueError, match="cannot evaluate '1 \\+'"):
        CarBuilder(cfg, syntax).plan()


def test_expressions_cannot_use_unsafe_builtins(cfg, car_dir):
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Adder
            enable: __import__('os') is None
        """)
    with pytest.raises(ValueError, match='cannot evaluate'):
        CarBuilder(cfg, car).plan()


def test_include_errors(cfg, car_dir):
    missing = write(car_dir / 'car.yaml',
                    'parts:\n  - include: nope/none.yaml\n')
    with pytest.raises(FileNotFoundError, match='nope/none.yaml'):
        CarBuilder(cfg, missing).plan()
    write(car_dir / 'inc.yaml', 'memory: {a: 1}\n')
    car = write(car_dir / 'car2.yaml', 'parts:\n  - include: inc.yaml\n')
    message = error_of_file(cfg, car)
    assert "unknown keys ['memory']" in message
    assert str(car_dir / 'inc.yaml') in message
    typo = write(car_dir / 'car3.yaml',
                 'parts:\n  - include: inc.yaml\n    inputs: [a]\n')
    assert "unknown keys ['inputs']" in error_of_file(cfg, typo)


def error_of_file(cfg, car):
    with pytest.raises(ValueError) as info:
        CarBuilder(cfg, car).plan()
    return str(info.value)


def test_yaml_top_level_must_be_a_mapping(cfg, car_dir):
    car = write(car_dir / 'car.yaml', '- a\n- b\n')
    with pytest.raises(ValueError, match='expected a mapping'):
        CarBuilder(cfg, car)


def test_nested_object_keys_are_checked(cfg, car_dir):
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            arguments:
              item: {{type: {THIS}.Adder, argument: {{offset: 1}}}}
        """)
    with pytest.raises(ValueError, match=r"unknown keys \['argument'\]"):
        CarBuilder(cfg, car).build()


def test_loop_settings_default_from_the_config(cfg, car_dir):
    # car_dir's myconfig.py sets DRIVE_LOOP_HZ = 50; MAX_LOOPS is central
    car = write(car_dir / 'car.yaml', 'parts: []\n')
    assert CarBuilder(cfg, car).loop_settings() == {
        'rate_hz': 50, 'max_loop_count': CENTRAL_MAX_LOOPS}
    assert cfg.MAX_LOOPS == CENTRAL_MAX_LOOPS
    central = dk.load_config(car_path=str(car_dir / 'empty'),
                             myconfig='none.py')
    assert central.DRIVE_LOOP_HZ == CENTRAL_LOOP_HZ


def test_loop_settings_from_the_yaml_override_one_key(cfg, car_dir):
    car = write(car_dir / 'car.yaml', """
        loop:
          max_loop_count: 7
        """)
    assert CarBuilder(cfg, car).loop_settings() == {
        'rate_hz': 50, 'max_loop_count': 7}
    both = write(car_dir / 'both.yaml', """
        loop:
          rate_hz: = cfg.DRIVE_LOOP_HZ * 2
          max_loop_count: = 2 + 3
        """)
    assert CarBuilder(cfg, both).loop_settings() == {
        'rate_hz': 100, 'max_loop_count': 5}


def test_unknown_loop_keys_are_errors(cfg, car_dir):
    car = write(car_dir / 'car.yaml', 'loop:\n  rate: 5\n')
    with pytest.raises(ValueError, match=r"unknown keys \['rate'\]"):
        CarBuilder(cfg, car).loop_settings()


def test_a_part_is_made_once_for_all_users(cfg, car_dir):
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Adder
            name: shared
            arguments: {{offset: 4}}
            inputs: [x, y]
            outputs: [sum]
          - type: {THIS}.Holder
            name: a
            arguments: {{item: = part.shared}}
            outputs: [one]
          - type: {THIS}.Holder
            name: b
            arguments: {{item: = part.shared}}
            outputs: [two]
        """)
    assembly = CarBuilder(cfg, car).build()
    assembly.vehicle.update_parts()
    mem = assembly.vehicle.mem
    shared = assembly.vehicle.parts[0]['part']
    assert mem['one'] is shared
    assert mem['two'] is shared
    assert shared.offset == 4
    assert assembly.plan.part_users() == {'shared': ['a', 'b']}


def test_a_member_of_a_part_is_a_plain_lookup(cfg, car_dir):
    car = write(car_dir / 'car.yaml', f"""
        parts:
          - type: {THIS}.Holder
            name: user
            arguments: {{item: part.shared.offset}}
            outputs: [seen]
          - type: {THIS}.Adder
            name: shared
            arguments: {{offset: 4}}
            inputs: [x, y]
            outputs: [sum]
        """)
    assembly = CarBuilder(cfg, car).build()
    assembly.vehicle.update_parts()
    assert assembly.vehicle.mem['seen'] == 4
    assert assembly.plan.part_users() == {'shared': ['user']}


def test_plain_lookups_resolve_and_other_text_stays_text(cfg, car_dir):
    car = write(car_dir / 'car.yaml', f"""
        options:
          size: 5
        parts:
          - type: {THIS}.Holder
            name: cfg_lookup
            arguments: {{item: cfg.DRIVE_LOOP_HZ}}
            outputs: [from_cfg]
          - type: {THIS}.Holder
            name: opt_lookup
            arguments: {{item: opt.size}}
            outputs: [from_opt]
          - type: {THIS}.Holder
            name: memory_lookup
            arguments: {{item: memory.d}}
            outputs: [from_memory]
          - type: {THIS}.Holder
            name: text
            arguments: {{item: cfg is a word}}
            outputs: [plain_text]
          - type: {THIS}.Holder
            name: dotted_text
            arguments: {{item: config.py}}
            outputs: [dotted]
        """)
    assembly = CarBuilder(cfg, car).build()
    assembly.vehicle.update_parts()
    mem = assembly.vehicle.mem
    assert mem['from_cfg'] == 50
    assert mem['from_opt'] == 5
    assert mem['from_memory'] is mem.d
    assert mem['plain_text'] == 'cfg is a word'
    assert mem['dotted'] == 'config.py'


@pytest.mark.parametrize('text, expected', [
    ('1', True), ('true', True), ('True', True), ('YES', True),
    ('on', True), ('0', False), ('false', False), ('No', False),
    ('OFF', False)])
def test_parse_bool(text, expected):
    assert parse_bool(text) is expected


@pytest.mark.parametrize('text', ['', '2', 'maybe', 'tru'])
def test_parse_bool_rejects_other_text(text):
    with pytest.raises(argparse.ArgumentTypeError,
                       match=f'expected true or false, got {text}'):
        parse_bool(text)


@pytest.mark.parametrize('default, expected', [
    (True, parse_bool), (None, str), (3, int), (1.5, float), ('a', str)])
def test_option_type_follows_the_default(default, expected):
    assert option_type(default) is expected


@pytest.mark.parametrize('default', [[1, 2], {'a': 1}])
def test_options_defaulting_to_collections_are_rejected(car_dir, default):
    car = write(car_dir / 'car.yaml', f'options:\n  bad: {default}\n')
    with pytest.raises(ValueError, match='single value'):
        parse_options(car, [])


def test_options_with_other_defaults_take_values(car_dir):
    car = write(car_dir / 'car.yaml', """
        options:
          model: null
          rate: 1.5
          count: 2
          name: abc
          enabled: true
        """)
    assert parse_options(car, []) == {
        'model': None, 'rate': 1.5, 'count': 2, 'name': 'abc',
        'enabled': True, 'verbose': False}
    args = ['--model', 'm.tflite', '--rate', '2.25', '--count', '9',
            '--name', 'x', '--enabled', 'off']
    assert parse_options(car, args) == {'model': 'm.tflite', 'rate': 2.25,
                                        'count': 9, 'name': 'x',
                                        'enabled': False, 'verbose': False}
    with pytest.raises(SystemExit):
        parse_options(car, ['--count', 'many'])


def test_load_config_without_a_config_py_uses_the_central_config(tmp_path):
    cfg = dk.load_config(config_path=str(tmp_path / 'config.py'),
                         car_path=str(tmp_path))
    assert cfg.CAR_PATH == str(tmp_path)
    assert cfg.DRIVE_LOOP_HZ == CENTRAL_LOOP_HZ
    assert cfg.MODELS_PATH == os.path.join(str(tmp_path), 'models')


def test_load_config_applies_myconfig_over_the_central_config(tmp_path):
    write(tmp_path / 'myconfig.py', f'DRIVE_LOOP_HZ = {PERSONAL_HZ}\n')
    cfg = dk.load_config(car_path=str(tmp_path))
    assert cfg.DRIVE_LOOP_HZ == PERSONAL_HZ
    assert cfg.IMAGE_W == dk.load_config(car_path=str(tmp_path / 'x'),
                                         myconfig='none.py').IMAGE_W
    write(tmp_path / 'other.py', 'DRIVE_LOOP_HZ = 5\n')
    cfg = dk.load_config(car_path=str(tmp_path), myconfig='other.py')
    assert cfg.DRIVE_LOOP_HZ == 5


def test_load_config_with_a_legacy_config_py_ignores_the_central(tmp_path):
    write(tmp_path / 'config.py', f"""
        import os
        CAR_PATH = os.path.dirname(os.path.realpath(__file__))
        DRIVE_LOOP_HZ = {LEGACY_HZ}
        IMAGE_W = {LEGACY_IMAGE_W}
        """)
    write(tmp_path / 'myconfig.py', f'DRIVE_LOOP_HZ = {PERSONAL_HZ}\n')
    cfg = dk.load_config(str(tmp_path / 'config.py'))
    assert cfg.DRIVE_LOOP_HZ == PERSONAL_HZ
    assert cfg.IMAGE_W == LEGACY_IMAGE_W
    assert cfg.CAR_PATH == str(tmp_path.resolve())
    # a setting only the central config has is missing
    assert not hasattr(cfg, 'CV_PID_P')


def test_find_legacy_config_prefers_the_script_folder(tmp_path,
                                                      monkeypatch):
    script_dir = tmp_path / 'script'
    work_dir = tmp_path / 'work'
    script_dir.mkdir()
    work_dir.mkdir()
    main = types.SimpleNamespace(__file__=str(script_dir / 'manage.py'))
    monkeypatch.setitem(sys.modules, '__main__', main)
    monkeypatch.chdir(work_dir)
    assert config_module.find_legacy_config() is None
    write(work_dir / 'config.py', 'A = 1\n')
    found = config_module.find_legacy_config()
    assert os.path.realpath(found) == str(work_dir.resolve() / 'config.py')
    write(script_dir / 'config.py', 'A = 2\n')
    found = config_module.find_legacy_config()
    assert os.path.realpath(found) == str(script_dir.resolve() / 'config.py')


def test_find_legacy_config_without_a_main_file(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, '__main__', types.SimpleNamespace())
    monkeypatch.chdir(tmp_path)
    assert config_module.find_legacy_config() is None
    write(tmp_path / 'config.py', 'A = 1\n')
    assert os.path.realpath(config_module.find_legacy_config()) == \
        str(tmp_path.resolve() / 'config.py')


def test_load_config_finds_a_legacy_config_in_the_current_folder(
        tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, '__main__', types.SimpleNamespace())
    monkeypatch.chdir(tmp_path)
    write(tmp_path / 'config.py', f'IMAGE_W = {LEGACY_IMAGE_W}\n')
    cfg = dk.load_config()
    assert cfg.IMAGE_W == LEGACY_IMAGE_W


def test_load_config_looks_for_a_legacy_config_only_in_the_car_path(
        tmp_path, monkeypatch):
    # a script that loads the config of ~/mycar finds that car's config.py
    # wherever it runs, and never the config.py of the current folder
    car, other = tmp_path / 'car', tmp_path / 'other'
    car.mkdir()
    other.mkdir()
    monkeypatch.setitem(sys.modules, '__main__', types.SimpleNamespace())
    monkeypatch.chdir(other)
    central_image_w = dk.load_config(car_path=str(car)).IMAGE_W
    write(other / 'config.py', f'IMAGE_W = {LEGACY_IMAGE_W}\n')
    assert dk.load_config(car_path=str(car)).IMAGE_W == central_image_w
    write(car / 'config.py', f'IMAGE_W = {LEGACY_IMAGE_W + 1}\n')
    assert dk.load_config(car_path=str(car)).IMAGE_W == LEGACY_IMAGE_W + 1


def test_config_body_skips_the_docstring(tmp_path):
    with_doc = write(tmp_path / 'a.py', '"""\nDoc\nstring\n"""\nimport os\n'
                                        'A = 1\n')
    assert base.config_body(with_doc) == ['import os\n', 'A = 1\n']
    no_doc = write(tmp_path / 'b.py', 'import os\n# c\nA = 1\n')
    assert base.config_body(no_doc) == ['import os\n', '# c\n', 'A = 1\n']
    # a string that is not the first statement is no docstring
    late = write(tmp_path / 'c.py', 'A = 1\n"""not doc"""\n')
    assert base.config_body(late) == ['A = 1\n', '"""not doc"""\n']
    empty = write(tmp_path / 'd.py', '')
    assert base.config_body(empty) == []
    only_doc = write(tmp_path / 'e.py', '"""Doc"""\n')
    assert base.config_body(only_doc) == []


def test_config_body_of_the_central_config_starts_after_its_docstring():
    lines = base.config_body(CENTRAL_CONFIG)
    assert lines[0] == '\n'
    assert lines[1] == 'import os\n'
    assert not any('CENTRAL CAR CONFIG' in line for line in lines)


def test_createcar_default_template_is_a_shipped_yaml(templates, tmp_path):
    write(templates / f'{base.DEFAULT_TEMPLATE}.yaml', 'parts: []\n')
    car = tmp_path / 'car'
    base.CreateCar().create_car(str(car), template=None)
    assert os.path.exists(car / 'car.yaml')


def test_createcar_keeps_an_existing_car_yaml_and_myconfig(templates,
                                                           tmp_path):
    car = tmp_path / 'car'
    car.mkdir()
    write(car / 'car.yaml', 'mine: 1\n')
    write(car / 'myconfig.py', 'MINE = 1\n')
    base.CreateCar().create_car(str(car), template='mini')
    with open(car / 'car.yaml') as f:
        assert f.read() == 'mine: 1\n'
    with open(car / 'myconfig.py') as f:
        assert f.read() == 'MINE = 1\n'
    base.CreateCar().create_car(str(car), template='mini', overwrite=True)
    with open(car / 'car.yaml') as f:
        assert f.read() == 'options:\n  loops: 2\nparts: []\n'


def test_check_template(templates, tmp_path):
    base.check_template('mini')
    with pytest.raises(ValueError, match="templates are \\['mini'\\]"):
        base.check_template('pytpl')
    with pytest.raises(ValueError, match='No car template'):
        base.copy_car_file('pytpl', str(tmp_path), True)
    # a Python car template with its config is no template any more
    write(templates / 'pytpl.py', '')
    write(templates / 'cfg_pytpl.py', '')
    with pytest.raises(ValueError, match='No car template'):
        base.check_template('pytpl')
    with pytest.raises(ValueError, match='No car template'):
        base.CreateCar().create_car(str(tmp_path / 'car'), template='pytpl')
    assert not os.path.exists(tmp_path / 'car')


def test_the_shipped_templates_are_found():
    names = base.car_templates()
    assert names == sorted(names)
    assert base.DEFAULT_TEMPLATE in names
    for name in names:
        assert os.path.exists(base.template_file(name, '.yaml'))


def test_profiler_report_uses_the_names_given_to_parts(caplog):
    vehicle = Vehicle()
    vehicle.add(Adder(), inputs=['a', 'b'], outputs=['c'], name='first')
    vehicle.add(Adder(), inputs=['a', 'c'], outputs=['d'], name='second')
    vehicle.add(Plain())
    assert [e['name'] for e in vehicle.parts] == ['first', 'second', 'Plain']
    for _ in range(PROFILED_LOOPS + 1):
        vehicle.update_parts()
    with caplog.at_level(logging.INFO, logger='donkeycar.vehicle'):
        vehicle.profiler.report()
    rows = [line.split('|')[1].strip() for line in caplog.text.splitlines()
            if '|' in line][1:]
    assert 'first' in rows and 'second' in rows and 'Plain' in rows
    assert 'Adder' not in rows
