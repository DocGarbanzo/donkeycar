# -*- coding: utf-8 -*-
from copy import copy

import pytest

import glob
import os
import re


import donkeycar as dk
from donkeycar.assembly.builder import load_car_file
from donkeycar.assembly.drive import drive
from donkeycar.config import CENTRAL_CONFIG, TEMPLATES_PATH
from donkeycar.config_migration import load_file
from donkeycar.management.base import (CreateCar, command_files,
                                       template_file)

YAML_CARS = ['basic', 'calibrate', 'complete', 'cv_control', 'donkey3',
             'donkey5', 'just_drive', 'path_follow', 'simulator', 'square']


def make_car(path, template):
    CreateCar().create_car(str(path), template=template, overwrite=True)
    return str(path)


def test_config(tmp_path):
    path = make_car(tmp_path, 'donkey5')
    assert not os.path.exists(os.path.join(path, 'config.py'))
    cfg = dk.load_config(car_path=path)
    assert cfg.CAR_PATH == path
    assert cfg.DATA_PATH == os.path.join(path, 'data')


def test_drive(tmp_path, monkeypatch):
    path = make_car(tmp_path, 'complete')
    with open(os.path.join(path, 'myconfig.py'), 'a') as myconfig:
        myconfig.write("\nCAMERA_TYPE = 'MOCK'\n")
        myconfig.write("USE_SSD1306_128_32 = False\n")
        myconfig.write("DRIVE_TRAIN_TYPE = 'MOCK'\n")
        myconfig.write("MAX_LOOPS = 10\n")
    monkeypatch.chdir(path)
    monkeypatch.setattr('donkeycar.assembly.drive.setup_logging',
                        lambda car_path: None)
    loops, _ = drive('car.yaml', [])
    assert loops == 10


@pytest.mark.parametrize('template', YAML_CARS)
def test_custom_templates(tmp_path, template):
    path = make_car(tmp_path, template)
    with open(os.path.join(path, 'car.yaml')) as car, \
            open(template_file(template, '.yaml')) as shipped:
        assert car.read() == shipped.read()
    for command in command_files(template):
        assert os.path.exists(os.path.join(path, f'{command}.yaml'))
    assert not os.path.exists(os.path.join(path, 'config.py'))
    assert not os.path.exists(os.path.join(path, 'manage.py'))
    cfg = dk.load_config(car_path=path)
    assert cfg.CAR_PATH == path


@pytest.fixture
def overwrite():
    return dict(ROI_CROP_TOP=88, TRANSFORMATIONS=['CROP'], SEQUENCE_LENGTH=8)


sub_set = [[], [0], [2], [0, 1]]


@pytest.mark.parametrize('sub_set', sub_set)
def test_config_overwrite(overwrite, sub_set, tmp_path):
    path = make_car(tmp_path, 'donkey5')
    cfg = dk.load_config(car_path=path)
    cfg_orig = copy(cfg)

    # check overwrite values are different
    for k, v in overwrite.items():
        assert getattr(cfg, k) != v, \
            "Config and overwrite values should be different"

    # select keys that should be used in overwrite
    use = [list(overwrite.keys())[i] for i in sub_set]

    # now overwrite
    cfg.from_dict(overwrite, use)
    # note, if use is empty all keys of overwrite will be used hence update
    # the list for checking if [] was passed
    use_effective = use or overwrite.keys()
    # check all values present in overwrite have been overwritten
    for k, v in cfg.__dict__.items():
        if k in use_effective:
            assert v == overwrite[k], \
                "Config and overwrite values should be same"
        else:
            assert v == cfg_orig.__dict__[k], \
                "Config and original config values should be same"


def yaml_files():
    """ Every car yaml file and include in the templates folder. """
    return sorted(glob.glob(os.path.join(TEMPLATES_PATH, '**', '*.yaml'),
                            recursive=True))


def test_central_config_has_every_setting_a_yaml_reads(tmp_path):
    central = vars(load_file(CENTRAL_CONFIG, str(tmp_path)))
    for path in yaml_files():
        with open(path) as f:
            used = set(re.findall(r'\bcfg\.([A-Z][A-Z0-9_]*)', f.read()))
        missing = sorted(used - set(central))
        assert not missing, f'{os.path.basename(path)} reads {missing}'


def includes_of(path):
    """ The include entries of the parts of a car yaml file. """
    return [e for e in load_car_file(path)['parts'] if 'include' in e]


def test_donkey3_and_donkey5_files_hold_the_full_car():
    # each donkey3 and donkey5 file is read on its own, without includes
    paths = glob.glob(os.path.join(TEMPLATES_PATH, 'donkey[35]*.yaml'))
    assert len(paths) == 12
    found = {os.path.basename(p): includes_of(p) for p in paths}
    assert not any(found.values()), found


def test_the_check_finds_the_yaml_files():
    names = {os.path.relpath(p, TEMPLATES_PATH) for p in yaml_files()}
    assert {'donkey5.yaml', 'common/pca9685_servo_esc.yaml'} <= names
