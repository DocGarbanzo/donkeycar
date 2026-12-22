"""
The status LED of the donkey5 car: the colour of each mode and the end
signal at shutdown.
"""
import importlib
import sys
from contextlib import contextmanager
from unittest import mock

import pytest


@contextmanager
def led_status_module():
    """ The led_status module, imported with mocks of the Pi's GPIO
    modules, which it imports at the top. """
    gpio = mock.MagicMock()
    modules = {'RPi': mock.MagicMock(GPIO=gpio), 'RPi.GPIO': gpio,
               'gpiozero': mock.MagicMock()}
    with mock.patch.dict(sys.modules, modules):
        sys.modules.pop('donkeycar.parts.led_status', None)
        yield importlib.import_module('donkeycar.parts.led_status')


@pytest.mark.parametrize('mode, color', [(0, (0, 1, 0)), (1, (1, 1, 1))])
def test_status_led_blinks_the_color_of_the_mode(mode, color):
    # mode 1 (a pilot drives) blinks white, which the eye tells from the
    # green of mode 0 better than yellow
    with led_status_module() as led_status:
        part = led_status.LEDStatusPi()
    part.run_threaded(mode=mode)
    part.led.blink.assert_called_with(on_color=color, on_time=0.3,
                                      off_time=0.3, background=True)


def test_status_led_ends_with_the_end_signal_twice_half_a_second_apart():
    # the end signal is three rounds of red, green, blue, white
    with led_status_module() as led_status:
        part = led_status.LEDStatusPi()
        part.led.blink.reset_mock()
        events = []
        part.led.blink.side_effect = \
            lambda **kwargs: events.append(kwargs['on_color'])
        with mock.patch.object(led_status.time, 'sleep', events.append):
            part.shutdown()
    end_signal = [(1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 1)] * 3
    assert events == end_signal + [0.5] + end_signal
    for c in part.led.blink.call_args_list:
        assert c.kwargs == dict(on_color=c.kwargs['on_color'], on_time=0.08,
                                off_time=0.04, n=1, background=False)
