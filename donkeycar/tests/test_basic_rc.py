#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
The RC receiver path of basic.yaml (USE_RC), through a real drive loop,
with gamepad settings that would scale and flip a gamepad.
"""

import logging
import os
import tempfile
import unittest
from unittest import mock

from donkeycar.config import TEMPLATES_PATH
from donkeycar.parts.controls.rc import RCReceiver
from donkeycar.tests.drive_harness import driving, load_template_config
from donkeycar.tests.fake_rc import FakePigpioDevice

CAR_FILE = os.path.join(TEMPLATES_PATH, 'basic.yaml')
#: gamepad settings that must not touch what the receiver reads
GAMEPAD = dict(JOYSTICK_STEERING_SCALE=0.8, JOYSTICK_MAX_THROTTLE=0.5,
               JOYSTICK_THROTTLE_DIR=-1.0, JOYSTICK_DEADZONE=0.01)


def one_pass(steering: float, throttle: float) -> tuple[float, float]:
    """ What the drivetrain receives for one pass at a stick position. """
    device = FakePigpioDevice()
    device.set_position(2, -1.0)  # switch down

    def receiver(**kwargs) -> RCReceiver:
        return RCReceiver(device=device, **kwargs)

    def move() -> None:
        device.set_position(0, steering)
        device.set_position(1, throttle)

    patch = mock.patch('donkeycar.parts.controls.factory.RCReceiver', receiver)
    with tempfile.TemporaryDirectory() as car_dir:
        cfg = load_template_config(car_dir, USE_RC=True, WEB_CONTROL_PORT=0,
                                   **GAMEPAD)
        with driving(CAR_FILE, cfg, [move], [patch]) as (drivetrain, _):
            return drivetrain.received[0]


class TestRCReceiverIsPassedThrough(unittest.TestCase):
    """
    The receiver already reads positive for forward and is limited by the
    transmitter, so the gamepad settings must not flip or scale it.
    """

    def setUp(self) -> None:
        logging.disable(logging.WARNING)
        self.addCleanup(logging.disable, logging.NOTSET)

    def test_forward_is_forward_at_full_value(self):
        assert one_pass(0.5, 0.5) == (0.5, 0.5)

    def test_reverse_is_reverse(self):
        assert one_pass(-0.5, -0.5) == (-0.5, -0.5)


if __name__ == '__main__':
    unittest.main()
