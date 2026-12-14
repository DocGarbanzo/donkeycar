# -*- coding: utf-8 -*-
from copy import copy

import pytest

import donkeycar as dk
import os

from donkeycar.assembly.drive import drive
from donkeycar.management.base import CreateCar, car_templates

YAML_CARS = ['complete', 'basic', 'square', 'donkey5']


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
    if template not in car_templates():
        pytest.skip(f'{template} is not a car yaml template yet')
    path = make_car(tmp_path, template)
    assert os.path.exists(os.path.join(path, 'car.yaml'))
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
