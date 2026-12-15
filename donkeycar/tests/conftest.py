"""
Fixtures shared by the tests of the car yaml templates.
"""
from types import SimpleNamespace
from unittest import mock

import pytest

# registers the creators outside the sys.modules patch of mighty_sdk,
# which would drop the module and register them a second time
import donkeycar.assembly.creators  # noqa: F401
from donkeycar.parts.mighty import MightyCamera, MightyLink
from donkeycar.tests import test_mighty_camera as camera_tests


@pytest.fixture
def car_dir(tmp_path, monkeypatch):
    """ A new car folder, the current directory of the test. """
    monkeypatch.chdir(tmp_path)
    return tmp_path


@pytest.fixture
def mighty_sdk():
    """
    The Mighty SDK.  Its clients are mocks; a test that sets frames to
    true gets fakes that deliver a 640x400 frame on connect, for the Mighty
    camera.  The camera measures 13.5 fps at start.  Every link must be
    released by the end of the test.
    """
    clients = []
    fps = 13.5

    def make_client(*args, **kwargs):
        made = camera_tests.FakeClient() if sdk.frames else mock.MagicMock()
        clients.append(made)
        return made

    sdk = SimpleNamespace(MightyClient=mock.MagicMock(side_effect=make_client),
                          MightyWebDevice=mock.MagicMock(), clients=clients,
                          frames=False)
    with mock.patch.dict('sys.modules', mighty_sdk=sdk), \
            mock.patch.object(MightyCamera, 'measure_fps', return_value=fps):
        yield sdk
    links = dict(MightyLink._links)
    MightyLink._links.clear()
    assert links == {}
