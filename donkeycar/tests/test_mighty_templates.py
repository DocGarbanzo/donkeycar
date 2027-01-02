"""
CAMERA_TYPE = "MIGHTY" in the car yaml templates, with the Mighty SDK
mocked: the camera of common/camera.yaml built from the central config,
and the complete car driven with it.  The colour camera check of
cv_control is tested in test_template_cv_control_yaml.py.
"""
import os
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import donkeycar as dk
from donkeycar.assembly.builder import CarBuilder
from donkeycar.config import CENTRAL_CONFIG, TEMPLATES_PATH
from donkeycar.parts.camera import CameraError
from donkeycar.parts.mighty import MightyCamera, MightyLink
from donkeycar.tests import test_mighty_camera as camera_tests

URL = 'http://192.168.7.1'
MEASURED_FPS = 17.8
COMPLETE_YAML = os.path.join(TEMPLATES_PATH, 'complete.yaml')


class GreyController:
    """A stand-in for a custom CV_CONTROLLER that works on greyscale images."""
    def __init__(self, pid, cfg):
        self.pid = pid
        self.calls = 0

    def run(self, image):
        self.calls += 1
        return 0.0, 0.0, image


class MightyTemplateCase(unittest.TestCase):
    """Mocks the SDK with fake clients that deliver one 640x400 frame on
    connect.

    The startup frame-rate measurement is fixed at MEASURED_FPS.
    """
    def setUp(self):
        self.clients = []

        def make_client(*args, **kwargs):
            client = camera_tests.FakeClient()
            self.clients.append(client)
            return client

        self.sdk = SimpleNamespace(
            MightyClient=MagicMock(side_effect=make_client),
            MightyWebDevice=MagicMock())
        patcher = patch.dict('sys.modules', mighty_sdk=self.sdk)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.measure = patch.object(MightyCamera, 'measure_fps',
                                    return_value=MEASURED_FPS).start()
        self.addCleanup(patch.stopall)
        # runs last: a failure cannot leak a link
        self.addCleanup(MightyLink._links.clear)
        self.addCleanup(self.assertEqual, MightyLink._links, {})
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.car_dir = temp.name

    def car_config(self, **settings):
        """The central config with the settings in the car's myconfig.py.

        WEB_CONTROL_PORT defaults to 0 (any free port). A car driven here
        starts the web controller in a thread that is never stopped, so on
        8887 it would hold that port for the rest of the pytest session and
        break test_scripts.py::test_drivesim, which needs 8887 (plan F29).
        """
        settings = dict(dict(WEB_CONTROL_PORT=0), **settings)
        with open(os.path.join(self.car_dir, 'myconfig.py'), 'wt') as myconfig:
            for name, value in settings.items():
                myconfig.write(f'{name} = {value!r}\n')
        return dk.load_config(car_path=self.car_dir)

    def get_camera(self, cfg):
        """The Mighty camera that common/camera.yaml makes for the config."""
        car_file = os.path.join(self.car_dir, 'camera.yaml')
        with open(car_file, 'w') as f:
            f.write('parts:\n  - include: common/camera.yaml\n')
        vehicle = CarBuilder(cfg, car_file).build().vehicle
        [row] = [row for row in vehicle.parts
                 if isinstance(row['part'], MightyCamera)]
        return row


class TemplateLoopSettingsTests(unittest.TestCase):
    """DRIVE_LOOP_HZ comes first and CAMERA_FRAMERATE defaults to it, so the
    Mighty frame-rate check (D14, D20) sees the loop rate unless overridden."""

    def test_camera_framerate_defaults_to_the_loop_rate(self):
        with open(CENTRAL_CONFIG) as source:
            lines = [line.split('#')[0].strip() for line in source]
        loop = next(i for i, line in enumerate(lines)
                    if line.startswith('DRIVE_LOOP_HZ ='))
        camera = next(i for i, line in enumerate(lines)
                      if line.startswith('CAMERA_FRAMERATE ='))
        self.assertEqual(lines[camera], 'CAMERA_FRAMERATE = DRIVE_LOOP_HZ')
        self.assertLess(loop, camera)
        self.assertTrue(any(line.startswith('MAX_LOOPS =')
                            for line in lines[loop:camera]))


class CompleteTemplateTests(MightyTemplateCase):
    def config(self, **settings):
        settings = dict(dict(CAMERA_TYPE='MIGHTY', IMAGE_W=160, IMAGE_H=100,
                             IMAGE_DEPTH=1, CAMERA_FRAMERATE=15), **settings)
        return self.car_config(**settings)

    def camera(self, cfg):
        camera = self.get_camera(cfg)['part']
        self.addCleanup(camera.shutdown)
        return camera

    def test_central_config_has_the_mighty_settings(self):
        cfg = self.config()
        self.assertEqual(cfg.MIGHTY_URL, URL)
        self.assertEqual(cfg.MIGHTY_CAMERA_WARMUP_SECS, 5.0)
        self.assertEqual(cfg.MIGHTY_CAMERA_FPS_CHECK_SECS, 2.0)
        self.assertEqual(cfg.MIGHTY_READ_CHUNK_BYTES, 1024)

    def test_read_chunk_size_is_passed_through(self):
        self.camera(self.config(MIGHTY_READ_CHUNK_BYTES=4096))
        self.sdk.MightyWebDevice.assert_called_once_with(
            base_url=URL, read_chunk_size=4096)

    def test_the_camera_is_built_from_config(self):
        cfg = self.config(IMAGE_DEPTH=1, MIGHTY_CAMERA_WARMUP_SECS=2.5)
        camera = self.camera(cfg)
        self.assertIsInstance(camera, MightyCamera)
        self.assertEqual(camera.url, URL)
        self.assertEqual(camera.size, (160, 100))
        self.assertEqual(camera.run_threaded().shape, (100, 160))
        self.assertEqual(camera.framerate, 15)
        self.measure.assert_called_once_with(2.0)
        self.sdk.MightyWebDevice.assert_called_once_with(
            base_url=URL, read_chunk_size=1024)

    def test_template_default_framerate_fails_with_the_fix(self):
        cfg = self.config(CAMERA_FRAMERATE=20)
        with self.assertRaisesRegex(
                CameraError, 'sending 17.8 fps.*CAMERA_FRAMERATE = 18,'):
            self.get_camera(cfg)

    def test_fps_check_secs_is_passed_through(self):
        self.camera(self.config(MIGHTY_CAMERA_FPS_CHECK_SECS=0.5))
        self.measure.assert_called_once_with(0.5)

    def test_template_default_size_fails_with_the_fix(self):
        cfg = self.config(IMAGE_H=120)
        with self.assertRaisesRegex(
                CameraError, 'set IMAGE_W = 192 and IMAGE_H = 120'):
            self.get_camera(cfg)

    def test_4_to_3_size_fails_with_the_fix(self):
        # cv_control's old default 320x240 is 4:3.
        cfg = self.config(IMAGE_W=320, IMAGE_H=240, CAMERA_FRAMERATE=12)
        with self.assertRaisesRegex(
                CameraError, 'IMAGE_W = 384 and IMAGE_H = 240'):
            self.get_camera(cfg)

    def test_the_camera_publishes_cam_image_array(self):
        row = self.get_camera(self.config(BGR2RGB=False))
        self.addCleanup(row['part'].shutdown)
        self.assertEqual(row['outputs'], ['cam/image_array'])
        self.assertIn('thread', row)

    def test_central_defaults_give_every_fix_in_one_error(self):
        # the central defaults: 192x144, IMAGE_DEPTH 3, CAMERA_FRAMERATE 40.
        cfg = self.car_config(CAMERA_TYPE='MIGHTY')
        self.assertEqual((cfg.IMAGE_W, cfg.IMAGE_H, cfg.IMAGE_DEPTH,
                          cfg.CAMERA_FRAMERATE), (192, 144, 3, 40))
        with self.assertRaises(CameraError) as caught:
            self.get_camera(cfg)
        message = str(caught.exception)
        self.assertIn('3 settings in myconfig.py need changing', message)
        for fix in ['IMAGE_W = 224 and IMAGE_H = 140', 'set IMAGE_DEPTH = 1',
                    'CAMERA_FRAMERATE = 18,']:
            self.assertIn(fix, message)

    def test_the_complete_car_drives_with_the_mighty_camera(self):
        cfg = self.config(USE_SSD1306_128_32=False, DRIVE_TRAIN_TYPE='MOCK',
                          USE_JOYSTICK_AS_DEFAULT=False, MAX_LOOPS=10)
        os.makedirs(cfg.DATA_PATH, exist_ok=True)
        loops, _ = CarBuilder(cfg, COMPLETE_YAML).build().start()
        self.assertEqual(loops, 10)
        [client] = self.clients
        client.connect.assert_called_once()
        client.unsubscribe_image.assert_called_once()
        client.disconnect.assert_called_once()

    def test_mono_frames_never_match_the_default_line_colour(self):
        # Documents the config comment: LineFollower's default yellow HSV
        # range needs saturation >= 50, and the Mighty's frames are grey.
        import cv2
        import numpy as np
        cfg = self.config(IMAGE_W=320, IMAGE_H=200, CAMERA_FRAMERATE=12)
        camera = self.camera(cfg)
        grey = camera.run_threaded()  # depth 1: the camera refuses 3 (D16)
        hsv = cv2.cvtColor(np.stack([grey] * 3, -1), cv2.COLOR_RGB2HSV)
        self.assertEqual(int(hsv[..., 1].max()), 0)
        mask = cv2.inRange(hsv, np.array(cfg.COLOR_THRESHOLD_LOW),
                           np.array(cfg.COLOR_THRESHOLD_HIGH))
        self.assertEqual(int(mask.max()), 0)


if __name__ == '__main__':
    unittest.main()
