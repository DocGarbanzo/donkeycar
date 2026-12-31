"""
Tests of `donkey parts`: the list of the part classes of donkeycar.parts
with their arguments and docstring summary, by car yaml type.
"""
import inspect
import sys
import time
from itertools import takewhile
from unittest import mock

import pytest

from donkeycar.assembly import part_list
from donkeycar.management.base import ListParts
from donkeycar.parts.camera import PiCamera
from donkeycar.parts.controls.behaviors import UserSteering

# the first line of the docstring of camera.PiCamera
PI_CAMERA_SUMMARY = ('RPi Camera class based on Bullseye\'s python class '
                     'Picamera2.')
PI_CAMERA_LINE = ('camera.PiCamera(image_w=160, image_h=120, image_d=3, '
                  'vflip=False, hflip=False)')
# modules that are not installed on every computer, and the libraries
# they need
MOCKED_LIBRARIES = {'dgym': ['gymnasium', 'gym_donkeycar'],
                    'realsense2': ['pyrealsense2']}
AT_HOST_LINE = ('dgym.DonkeyGymEnv.at_host(loop_hz=None, hide_cuda=False, '
                '**arguments)')
AT_HOST_SUMMARY = ('A DonkeyGymEnv that starts a new simulator only if none '
                   'answers at the host already.')
FROM_CONFIG_LINE = 'realsense2.RS_T265.from_config(cfg)'
FROM_CONFIG_SUMMARY = ('The T265 without image output, which the python API '
                       'does not deliver. With wheel odometry (HAVE_ODOM) it '
                       'reads the odometry calibration file '
                       'WHEEL_ODOM_CALIB, which must exist.')
PLOTTER_LINE = 'plot.Plotter(*names: str)'
# upper limit in seconds of `donkey parts` over all modules, with room for
# slow CI runners (it takes about 5 s on a laptop)
ALL_MODULES_SECONDS = 120


def words(text):
    """ The words of a text, joined by single spaces. """
    return ' '.join(text.split())


def summary_after(lines, head):
    """ The wrapped summary lines below an entry head, as one line. """
    below = lines[lines.index(head) + 1:]
    indented = takewhile(lambda line: line.startswith(' '), below)
    return ' '.join(line.strip() for line in indented)


def first_line(made_by):
    """ The first line of the docstring of a class or method. """
    return inspect.getdoc(made_by).splitlines()[0]


def test_the_camera_list_has_the_pi_camera_with_its_arguments():
    text = part_list.parts_text('camera')
    arguments = list(inspect.signature(PiCamera).parameters)
    line = next(line for line in text.splitlines()
                if line.startswith('camera.PiCamera('))
    assert line == 'camera.PiCamera(' + ', '.join(
        f'{name}={inspect.signature(PiCamera).parameters[name].default!r}'
        for name in arguments) + ')'
    assert first_line(PiCamera) in words(text)


def test_a_module_lists_only_its_own_classes():
    [listed] = part_list.list_parts('camera')
    assert listed.name == 'camera' and listed.error == ''
    types_ = [entry.type for entry in listed.entries]
    assert all(t.startswith('camera.') for t in types_)
    assert 'camera.PiCamera' in types_ and 'camera.MockCamera' in types_
    # imported into camera from another module, so not listed there
    assert not any(t.endswith('.Image') for t in types_)


def test_a_package_lists_its_modules():
    names = part_list.module_names('controls')
    assert 'controls' in names and 'controls.behaviors' in names
    assert all(n == 'controls' or n.startswith('controls.') for n in names)
    assert 'camera' not in names


def test_class_methods_that_make_parts_are_listed():
    [listed] = part_list.list_parts('controls.behaviors')
    entries = {entry.type: entry for entry in listed.entries}
    made_by = entries['controls.behaviors.UserSteering.from_config']
    assert made_by.arguments == '(cfg: Any)'
    assert made_by.summary.startswith(first_line(UserSteering.from_config))
    # a class method that does not make its class is not a part maker
    [keras] = part_list.list_parts('keras')
    assert 'keras.KerasIMU' in [e.type for e in keras.entries]
    assert 'keras.KerasIMU.imu_array' not in [e.type for e in keras.entries]


def test_a_module_that_cannot_be_imported_is_listed_as_such(monkeypatch):
    broken = 'donkeycar.parts.surely_broken_module'
    monkeypatch.setattr(part_list, 'module_names',
                        lambda prefix='': ['surely_broken_module', 'plot'])
    monkeypatch.delitem(sys.modules, broken, raising=False)
    text = part_list.parts_text()
    assert text.splitlines()[0] == (
        "surely_broken_module: not importable here: ModuleNotFoundError: "
        f"No module named '{broken}'")
    assert PLOTTER_LINE in text


def test_a_module_whose_import_raises_is_not_an_error(monkeypatch):
    def raise_on_import(name):
        raise RuntimeError('no hardware here')
    monkeypatch.setattr(part_list.importlib, 'import_module',
                        raise_on_import)
    listed = part_list.list_module('raising')
    assert listed.entries == []
    assert listed.text() == ('raising: not importable here: RuntimeError: '
                             'no hardware here')


def test_donkey_parts_prints_the_list_of_a_module(capsys):
    ListParts().run(['plot'])
    assert capsys.readouterr().out == part_list.parts_text('plot') + '\n'
    assert part_list.parts_text('plot').splitlines()[0] \
        == PLOTTER_LINE


def test_donkey_parts_camera_prints_only_camera_classes(capsys):
    ListParts().run(['camera'])
    lines = capsys.readouterr().out.splitlines()
    heads = [line for line in lines if not line.startswith(' ')]
    assert PI_CAMERA_LINE in heads
    assert summary_after(lines, PI_CAMERA_LINE) == PI_CAMERA_SUMMARY
    assert all(line.startswith('camera.') for line in heads)


def test_donkey_parts_without_argument_lists_all_modules(capsys):
    start = time.monotonic()
    ListParts().run([])
    assert time.monotonic() - start < ALL_MODULES_SECONDS
    out = capsys.readouterr().out
    heads = [line for line in out.splitlines() if not line.startswith(' ')]
    assert PI_CAMERA_LINE in heads
    assert PLOTTER_LINE in heads
    assert out == part_list.parts_text() + '\n'


@pytest.fixture
def mocked_libraries(monkeypatch):
    """ dgym and realsense2 imported with their libraries mocked, and
    removed from the imports again afterwards. """
    import donkeycar.parts as parts
    libraries = [lib for libs in MOCKED_LIBRARIES.values() for lib in libs]
    for module in MOCKED_LIBRARIES:
        monkeypatch.delitem(sys.modules, f'donkeycar.parts.{module}',
                            raising=False)
    for library in libraries:
        monkeypatch.setitem(sys.modules, library, mock.MagicMock())
    yield
    for module in MOCKED_LIBRARIES:
        sys.modules.pop(f'donkeycar.parts.{module}', None)
        vars(parts).pop(module, None)


def test_part_making_class_methods_are_listed(mocked_libraries):
    text = part_list.parts_text('dgym') + '\n' \
        + part_list.parts_text('realsense2')
    lines = text.splitlines()
    assert summary_after(lines, AT_HOST_LINE) == AT_HOST_SUMMARY
    assert summary_after(lines, FROM_CONFIG_LINE) == FROM_CONFIG_SUMMARY
    assert 'not importable' not in text


def test_an_unknown_module_prints_that_it_is_unknown():
    assert part_list.parts_text('surely_no_such_module') \
        == 'No module surely_no_such_module in donkeycar.parts'


class Documented:
    """ A documented part. """
    def run(self):
        return None


class Undocumented(Documented):
    pass


def test_a_class_without_its_own_docstring_has_none():
    assert part_list.summary_of(Documented) == 'A documented part.'
    assert part_list.summary_of(Undocumented) == '(no docstring)'
