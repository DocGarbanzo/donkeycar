"""
Tests of the pilot part: it takes its model type and training settings
from the pilot database, applies the image transformations of the training
itself, passes on only the inputs its model reads, and leaves the car
configuration as it is.
"""
from unittest import mock

import numpy as np
import pytest

from donkeycar.parts.image_transformations import ImageTransformations
from donkeycar.parts.pilot_loader import IMU_INPUT, LAP_PCT_INPUT, Pilot
from donkeycar.pipeline.database import trained_model
from donkeycar.tests.yaml_car_fakes import (
    PILOT_ANGLE, PILOT_THROTTLE, add_model, car_config, fake_models)

IMAGE = 'cam/image_array'
INPUTS = [IMAGE, IMU_INPUT, LAP_PCT_INPUT]
IMU_VALUE, LAP_PCT_VALUE = [0.1] * 6, [0.5, 0.5, 0.5]
#: the rows of the image that ROI_CROP_TOP blacks out
CROP_ROWS = 20


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    fake_models(monkeypatch)
    return car_config(tmp_path)


def camera_image(cfg):
    return np.full((cfg.IMAGE_H, cfg.IMAGE_W, 3), 100, dtype=np.uint8)


def test_the_model_type_comes_from_the_database_entry(cfg):
    model = add_model(cfg, model_type='sq_mem_lap')
    pilot = Pilot(cfg, model, model_type='linear', inputs=INPUTS)
    assert pilot.model_type == 'tflite_sq_mem_lap'
    assert pilot.model.loaded == [model]


def test_without_an_entry_the_type_is_the_model_type_argument(cfg):
    model = add_model(cfg, model_type='sq_mem_lap', name='other')
    unknown = model.replace('other', 'unknown')
    open(unknown, 'w').close()
    assert Pilot(cfg, unknown, 'linear').model_type == 'linear'


def test_without_a_model_file_the_model_is_untrained(cfg):
    pilot = Pilot(cfg, None, 'linear')
    assert pilot.model_type == 'linear' and pilot.model.loaded == []


def test_an_unknown_model_file_is_refused_before_making_a_model(cfg):
    with mock.patch('donkeycar.utils.get_model_by_type') as make, \
            pytest.raises(ValueError, match='Unknown extension'):
        Pilot(cfg, 'pilot.onnx', 'linear')
    make.assert_not_called()


def test_the_training_transformations_apply_and_cfg_stays(cfg):
    model = add_model(cfg, TRANSFORMATIONS=['CROP'], ROI_CROP_TOP=CROP_ROWS,
                      SEQUENCE_LENGTH=7, USER_SETTING=1)
    before = (cfg.TRANSFORMATIONS, cfg.ROI_CROP_TOP, cfg.SEQUENCE_LENGTH)
    pilot = Pilot(cfg, model, 'linear', inputs=[IMAGE])
    assert pilot.run(camera_image(cfg)) == (PILOT_ANGLE, PILOT_THROTTLE)
    image, = pilot.model.received[-1]
    assert image[:CROP_ROWS].max() == 0 and image[CROP_ROWS:].min() == 100
    # the model is made with the training settings, the car keeps its own
    assert pilot.model.cfg.SEQUENCE_LENGTH == 7
    assert not hasattr(pilot.model.cfg, 'USER_SETTING')
    assert (cfg.TRANSFORMATIONS, cfg.ROI_CROP_TOP, cfg.SEQUENCE_LENGTH) \
        == before


def test_the_pilot_sees_what_the_old_transformation_part_gave(cfg):
    """ The decision to drop the yaml ImageTransformations part: the image
    the model gets is the same as that part made from the same settings. """
    cfg.TRANSFORMATIONS, cfg.ROI_CROP_TOP = ['CROP'], CROP_ROWS
    cfg.POST_TRANSFORMATIONS = ['RGB2BGR']
    image = camera_image(cfg)
    image[:, :, 0] = 7
    old_part = ImageTransformations(cfg, 'TRANSFORMATIONS',
                                    'POST_TRANSFORMATIONS')
    expected = old_part.run(image.copy())
    pilot = Pilot(cfg, None, 'linear', inputs=[IMAGE])
    pilot.run(image.copy())
    np.testing.assert_array_equal(pilot.model.received[-1][0], expected)
    # making the part twice does not grow the lists of the config
    assert cfg.TRANSFORMATIONS == ['CROP']


@pytest.mark.parametrize('model_type, passed', [
    ('sq_mem_lap', [LAP_PCT_VALUE]), ('sq_imu', [IMU_VALUE]),
    ('imu', [IMU_VALUE]),
    ('linear', [])])
def test_each_model_gets_the_inputs_it_reads(cfg, model_type, passed):
    model = add_model(cfg, model_type=model_type)
    pilot = Pilot(cfg, model, inputs=INPUTS)
    image = camera_image(cfg)
    pilot.run(image, IMU_VALUE, LAP_PCT_VALUE)
    received = pilot.model.received[-1]
    assert received[0] is image and list(received[1:]) == passed


def test_other_inputs_always_go_to_the_model(cfg):
    pilot = Pilot(cfg, None, 'linear',
                  inputs=[IMAGE, 'behavior/one_hot_state_array',
                          LAP_PCT_INPUT])
    pilot.run(None, [1, 0], LAP_PCT_VALUE)
    assert pilot.model.received[-1] == (None, [1, 0])


def test_a_model_input_missing_from_the_inputs_is_an_error(cfg):
    model = add_model(cfg, model_type='sq_mem_lap')
    with pytest.raises(ValueError, match=r"reads \['lap_pct'\]"):
        Pilot(cfg, model, inputs=[IMAGE, IMU_INPUT])


def test_trained_model_reads_the_database_without_changing_cfg(cfg):
    model = add_model(cfg, model_type='sq_imu', TRANSFORMATIONS=['CROP'],
                      IMAGE_W=10)
    assert trained_model(cfg, model) == ('tflite_sq_imu',
                                         {'TRANSFORMATIONS': ['CROP']})
    assert cfg.TRANSFORMATIONS == [] and cfg.IMAGE_W != 10
    assert trained_model(cfg, 'models/other.tflite') == (None, {})
    assert trained_model(cfg, None) == (None, {})
