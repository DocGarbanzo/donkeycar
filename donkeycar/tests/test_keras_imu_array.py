"""
Tests for KerasIMU.imu_array and KerasIMU.x_transform with real TubRecords.
"""
import numpy as np
import pytest
from PIL import Image

pytest.importorskip('tensorflow')
from donkeycar.config import Config
from donkeycar.parts.keras import KerasIMU
from donkeycar.pipeline.types import TubRecord

# Distinct values per axis so a wrong order or key is detected.
ACCEL = [0.1, 0.2, 0.3]
GYRO = [0.4, 0.5, 0.6]
# Old scalar keys, in order acl_x, acl_y, acl_z, gyr_x, gyr_y, gyr_z.
SCALARS = {'imu/acl_x': 1.0, 'imu/acl_y': 2.0, 'imu/acl_z': 3.0,
           'imu/gyr_x': 4.0, 'imu/gyr_y': 5.0, 'imu/gyr_z': 6.0}
# Image used for x_transform (height, width, channels) and file name.
IMG_SHAPE = (120, 160, 3)
IMG_NAME = 'img.png'


def make_record(tmp_path, **imu_fields):
    (tmp_path / 'images').mkdir(exist_ok=True)
    img = np.full(IMG_SHAPE, 9, dtype=np.uint8)
    Image.fromarray(img).save(tmp_path / 'images' / IMG_NAME)
    underlying = {'cam/image_array': IMG_NAME, 'user/angle': 0.0,
                  'user/throttle': 0.0, 'user/mode': 'user'}
    underlying.update(imu_fields)
    cfg = Config()
    cfg.IMAGE_H, cfg.IMAGE_W, cfg.IMAGE_DEPTH = IMG_SHAPE
    return TubRecord(cfg, str(tmp_path), underlying)


def test_vector_keys(tmp_path):
    rec = make_record(tmp_path, **{'imu/accel': ACCEL, 'imu/gyro': GYRO})
    out = KerasIMU.imu_array(rec)
    assert isinstance(out, np.ndarray)
    assert out.tolist() == ACCEL + GYRO


def test_vector_keys_win_over_scalar_keys(tmp_path):
    fields = dict(SCALARS)
    fields.update({'imu/accel': ACCEL, 'imu/gyro': GYRO})
    out = KerasIMU.imu_array(make_record(tmp_path, **fields))
    assert out.tolist() == ACCEL + GYRO


def test_scalar_keys_fallback(tmp_path):
    out = KerasIMU.imu_array(make_record(tmp_path, **SCALARS))
    assert out.tolist() == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


def test_only_one_vector_key_falls_back_to_scalars(tmp_path):
    fields = dict(SCALARS)
    fields['imu/accel'] = ACCEL
    out = KerasIMU.imu_array(make_record(tmp_path, **fields))
    assert out.tolist() == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


def test_missing_keys_raise(tmp_path):
    with pytest.raises(KeyError):
        KerasIMU.imu_array(make_record(tmp_path))


@pytest.mark.parametrize('fields, expected', [
    ({'imu/accel': ACCEL, 'imu/gyro': GYRO}, ACCEL + GYRO),
    (SCALARS, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0])])
def test_x_transform_returns_imu_in(tmp_path, fields, expected):
    pilot = KerasIMU(input_shape=IMG_SHAPE)
    x = pilot.x_transform(make_record(tmp_path, **fields), lambda im: im)
    assert x['imu_in'].tolist() == expected
    assert x['img_in'].shape == IMG_SHAPE
    assert (x['img_in'] == 9).all()
