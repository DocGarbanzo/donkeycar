"""
Loading a pilot's model file at start and reloading it when it changes.
"""
from unittest import mock

import pytest

from donkeycar.assembly import factory
from donkeycar.parts.pilot_loader import (
    PilotReloader, check_model_path, load_pilot, reload_pilot)


class FakePilot:
    def __init__(self):
        self.loaded = []
        self.model = mock.Mock()

    def load(self, model_path):
        self.loaded.append(model_path)


@pytest.mark.parametrize('path', ['a.h5', 'a.keras', 'a.tflite', 'a.trt',
                                  'a.pth', 'a.json'])
def test_known_model_files(path):
    check_model_path(path)


def test_an_unknown_model_file_is_refused():
    with pytest.raises(ValueError, match='Unknown extension'):
        check_model_path('model.onnx')


def test_a_whole_model_is_loaded():
    pilot = FakePilot()
    load_pilot(pilot, 'models/pilot.h5')
    assert pilot.loaded == ['models/pilot.h5']


def test_a_json_model_loads_architecture_then_weights():
    pilot = FakePilot()
    with mock.patch('donkeycar.parts.pilot_loader.load_model_json') as js:
        load_pilot(pilot, 'models/pilot.json')
    js.assert_called_once_with(pilot, 'models/pilot.json')
    pilot.model.load_weights.assert_called_once_with('models/pilot.weights')


def test_a_json_model_reloads_only_its_weights():
    pilot = FakePilot()
    with mock.patch('donkeycar.parts.pilot_loader.load_model_json') as js:
        reload_pilot(pilot, 'models/pilot.json')
    js.assert_not_called()
    pilot.model.load_weights.assert_called_once_with('models/pilot.weights')


def test_the_reloader_reloads_only_when_triggered():
    pilot = FakePilot()
    reloader = PilotReloader(pilot, 'pilot.tflite')
    reloader.run(False)
    reloader.run(None)
    assert pilot.loaded == []
    reloader.run(True)
    assert pilot.loaded == ['pilot.tflite']


def test_the_pilot_creator_makes_and_loads_the_pilot():
    pilot = FakePilot()
    with mock.patch('donkeycar.utils.get_model_by_type',
                    return_value=pilot) as get:
        made = factory.make('pilot', {'cfg': 'cfg', 'model_type': 'linear',
                                      'model_path': 'p.h5'})
    get.assert_called_once_with('linear', 'cfg')
    assert made is pilot and pilot.loaded == ['p.h5']


def test_the_pilot_creator_refuses_an_unknown_file_before_making():
    with mock.patch('donkeycar.utils.get_model_by_type') as get, \
            pytest.raises(ValueError):
        factory.make('pilot', {'cfg': None, 'model_type': 'linear',
                               'model_path': 'p.onnx'})
    get.assert_not_called()


def test_the_pilot_creator_without_a_file_makes_an_untrained_pilot():
    with mock.patch('donkeycar.utils.get_model_by_type') as get:
        made = factory.make('pilot', {'cfg': 'cfg', 'model_type': 'linear'})
    get.assert_called_once_with('linear', 'cfg')
    assert made is get.return_value
    made.load.assert_not_called()
