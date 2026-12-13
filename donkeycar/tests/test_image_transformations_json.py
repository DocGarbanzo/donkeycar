"""
Tests for the json driven image transforms in
donkeycar.parts.image_transformations.
"""
import json

import numpy as np
import pytest

from donkeycar.parts import cv as cv_parts
from donkeycar.parts.image_transformations import (
    ImgTransformList, img_transform_from_json, img_transform_list_from_json,
    load_img_transform_json)

# Test image size (height, width, channels) and constant pixel value.
HEIGHT, WIDTH, DEPTH = 8, 10, 3
PIXEL = 7
# Scale factor used by the SCALE transform.
SCALE = 2.0
# Crop margins, in pixels.
CROP_LEFT, CROP_TOP, CROP_RIGHT, CROP_BOTTOM = 2, 1, 3, 2
# Trapeze edge insets, in pixels.
TRAPEZE = dict(upper_left=2, upper_right=2, lower_left=0, lower_right=0,
               top=1, bottom=1)
CROP = dict(left=CROP_LEFT, top=CROP_TOP, right=CROP_RIGHT,
            bottom=CROP_BOTTOM)
# Mask fill colour; 255 is truthy, so the mask keeps the image pixel.
FILL = [255, 255, 255]


@pytest.fixture
def image():
    return np.full((HEIGHT, WIDTH, DEPTH), PIXEL, dtype=np.uint8)


def test_load_valid_file(tmp_path):
    content = [["SCALE", {"scale": SCALE}], ["RGB2BGR"]]
    path = tmp_path / 'ok.json'
    path.write_text(json.dumps(content))
    assert load_img_transform_json(str(path)) == content


def test_load_invalid_json_raises_decode_error(tmp_path):
    path = tmp_path / 'bad.json'
    path.write_text('[["SCALE", {')
    with pytest.raises(json.JSONDecodeError):
        load_img_transform_json(str(path))


def test_load_missing_file_raises_oserror(tmp_path):
    with pytest.raises(OSError):
        load_img_transform_json(str(tmp_path / 'missing.json'))


def test_scale_from_json(image):
    transform = img_transform_from_json(["SCALE", {"scale": SCALE}])
    assert isinstance(transform, cv_parts.ImageScale)
    assert transform.scale == SCALE and transform.scale_height == SCALE
    out = transform.run(image)
    assert out.shape == (int(HEIGHT * SCALE), int(WIDTH * SCALE), DEPTH)
    assert (out == PIXEL).all()


def test_crop_from_json(image):
    transform = img_transform_from_json(["CROP", CROP])
    assert isinstance(transform, cv_parts.ImgCropMask)
    out = transform.run(image)
    assert out.shape == image.shape
    expected = np.zeros_like(image)
    expected[CROP_TOP:HEIGHT - CROP_BOTTOM,
             CROP_LEFT:WIDTH - CROP_RIGHT] = PIXEL
    # fillConvexPoly includes the polygon border pixels
    inside = out[CROP_TOP + 1:HEIGHT - CROP_BOTTOM - 1,
                 CROP_LEFT + 1:WIDTH - CROP_RIGHT - 1]
    assert (inside == PIXEL).all()
    assert (out[:CROP_TOP] == 0).all()
    assert (out[:, :CROP_LEFT] == 0).all()
    assert (out[:, WIDTH - CROP_RIGHT + 1:] == 0).all()
    assert (out[HEIGHT - CROP_BOTTOM + 1:] == 0).all()


def test_trapeze_edge_from_json(image):
    transform = img_transform_from_json(["TRAPEZE_EDGE", TRAPEZE])
    assert isinstance(transform, cv_parts.ImgTrapezoidalEdgeMask)
    assert transform.upper_left == TRAPEZE['upper_left']
    assert transform.bottom == TRAPEZE['bottom']
    out = transform.run(image)
    assert out.shape == image.shape
    # row 0 is above `top` and masked; the polygon includes its bottom edge
    # row (height - bottom), so with lower_left=0 that corner is kept
    assert (out[0] == 0).all()
    assert (out[HEIGHT - TRAPEZE['bottom'], 0] == PIXEL).all()
    assert (out[HEIGHT // 2, WIDTH // 2] == PIXEL).all()
    # upper corners are cut away by the trapeze slope
    assert (out[TRAPEZE['top'], 0] == 0).all()


def test_unknown_transform_raises():
    with pytest.raises(ValueError):
        img_transform_from_json(["NOPE", {}])


def test_list_from_json_requires_list():
    with pytest.raises(TypeError):
        img_transform_list_from_json("SCALE")


def test_transform_list_runs_in_order(image, tmp_path):
    # scale first, then crop: the crop margins refer to the scaled image.
    # In the opposite order the output would differ.
    config = [["SCALE", {"scale": SCALE}], ["CROP", CROP]]
    path = tmp_path / 'pipeline.json'
    path.write_text(json.dumps(config))
    tlist = ImgTransformList.fromJson(str(path))
    out = tlist.run(image)
    h, w = int(HEIGHT * SCALE), int(WIDTH * SCALE)
    assert out.shape == (h, w, DEPTH)
    assert (out[:CROP_TOP] == 0).all()
    assert (out[h // 2, w // 2] == PIXEL).all()
    # the left margin is CROP_LEFT pixels of the scaled image
    assert (out[h // 2, :CROP_LEFT] == 0).all()
    assert (out[h // 2, CROP_LEFT + 1] == PIXEL).all()
    reversed_list = ImgTransformList(list(reversed(tlist.transforms)))
    swapped = reversed_list.run(image)
    assert swapped.shape == (int(HEIGHT * SCALE), int(WIDTH * SCALE), DEPTH)
    assert not np.array_equal(swapped, out)


def test_transform_list_shutdown_clears_masks(image):
    tlist = ImgTransformList([img_transform_from_json(["CROP", CROP])])
    tlist.run(image)
    assert tlist.transforms[0].masks
    tlist.shutdown()
    assert tlist.transforms[0].masks == {}


# Pixel inset used by the TRAPEZE transform test.
TRAPEZE_MASK = dict(left=2, right=WIDTH - 2, bottom_left=0,
                    bottom_right=WIDTH, top=1, bottom=HEIGHT - 1)


@pytest.mark.parametrize('name, cls', [
    ('RGB2GRAY', cv_parts.ImgRGB2GRAY), ('RGB2BGR', cv_parts.ImgRGB2BGR),
    ('BLUR', cv_parts.ImgSimpleBlur), ('GBLUR', cv_parts.ImgGaussianBlur),
    ('CROP', cv_parts.ImgCropMask)])
def test_entry_without_args_uses_defaults(name, cls):
    assert isinstance(img_transform_from_json([name]), cls)


def test_rgb2gray_without_args_converts_image(image):
    out = img_transform_from_json(["RGB2GRAY"]).run(image)
    assert out.shape == (HEIGHT, WIDTH)
    assert (out == PIXEL).all()


def test_trapeze_from_json(image):
    transform = img_transform_from_json(["TRAPEZE", TRAPEZE_MASK])
    assert isinstance(transform, cv_parts.ImgTrapezoidalMask)
    assert transform.top_left == TRAPEZE_MASK['left']
    out = transform.run(image)
    assert out.shape == image.shape
    assert (out[0] == 0).all()
    assert (out[HEIGHT // 2, WIDTH // 2] == PIXEL).all()
    assert (out[TRAPEZE_MASK['top'], 0] == 0).all()


CUSTOM_SOURCE = '''
class CustomDouble:
    def __init__(self, config):
        self.module = config.CUSTOM_DOUBLE_MODULE

    def run(self, image):
        return image * 2
'''


def test_custom_transform_loaded_from_file(image, tmp_path):
    module_path = tmp_path / 'custom_double_mod.py'
    module_path.write_text(CUSTOM_SOURCE)
    args = {"CUSTOM_DOUBLE_MODULE": str(module_path),
            "CUSTOM_DOUBLE_CLASS": "CustomDouble"}
    transform = img_transform_from_json(["CUSTOM_DOUBLE", args])
    assert type(transform).__name__ == 'CustomDouble'
    assert transform.module == str(module_path)
    assert (transform.run(image) == PIXEL * 2).all()


def test_custom_transform_missing_class_raises(tmp_path):
    module_path = tmp_path / 'custom_missing_mod.py'
    module_path.write_text(CUSTOM_SOURCE)
    args = {"CUSTOM_MISSING_MODULE": str(module_path)}
    with pytest.raises(ValueError):
        img_transform_from_json(["CUSTOM_MISSING", args])


@pytest.mark.parametrize('bad', ["SCALE", {"SCALE": 1}, None, []])
def test_non_list_config_raises_type_error(bad):
    with pytest.raises(TypeError):
        img_transform_from_json(bad)
