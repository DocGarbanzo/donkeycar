"""
The serial protocol between donkeycar/parts/pico.py on the Pi and the
firmware pico/circuit/code.py on the Pico: the setup keys the Pi sends are
the keys the firmware reads, and a removed input pin is no longer reported.
"""
import importlib.util
import json
import sys
import time
from pathlib import Path
from unittest.mock import MagicMock

import pytest
import serial

FIRMWARE = Path(__file__).parents[2] / 'pico' / 'circuit' / 'code.py'
FIRMWARE_MODULES = ('board', 'digitalio', 'analogio', 'pulseio', 'pwmio',
                    'usb_cdc', 'microcontroller', 'rp2pio', 'adafruit_pioasm')


class FakeSerial:
    """ A serial port that records what the Pi writes and answers every
    read with an empty json dictionary. """
    def __init__(self, *args, **kwargs):
        self.written = []

    def write(self, data):
        self.written.append(data.decode())

    def read_until(self):
        time.sleep(0.002)
        return b'{}\n'

    def reset_input_buffer(self):
        pass

    def reset_output_buffer(self):
        pass

    def close(self):
        pass

    def setup_dicts(self):
        """ The setup dictionaries written, without the first one that
        clears all pins. """
        dicts = [json.loads(line) for line in self.written]
        setups = [d for d in dicts if 'input_pins' in d or 'output_pins' in d]
        return setups[1:]


@pytest.fixture
def pico(monkeypatch):
    """ A Pico on a fake serial port, used by every Pico pin. """
    from donkeycar.parts import pico as pico_module
    monkeypatch.setattr(serial, 'Serial', FakeSerial)
    made = pico_module.Pico(port='fake')
    monkeypatch.setattr(pico_module, 'instance', made)
    yield made
    made.stop()


@pytest.fixture
def firmware(monkeypatch):
    """ The Pico firmware module, with its CircuitPython modules faked. """
    for name in FIRMWARE_MODULES:
        monkeypatch.setitem(sys.modules, name, MagicMock())
    spec = importlib.util.spec_from_file_location('pico_firmware', FIRMWARE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_pwm_output_pin_sends_the_duty_cycle_key(pico):
    from donkeycar.parts.pins import PwmPinPico
    PwmPinPico(15, frequency_hz=60).start(duty=0.07)
    assert pico.serial.setup_dicts() == [{'output_pins': {'GP15': {
        'mode': 'PWM', 'duty_cycle': 0.07, 'frequency': 60}}}]
    assert pico.send_dict['GP15'] == 0.07


def test_pwm_input_pin_sends_the_duty_center_key(pico):
    from donkeycar.parts.pins import InputPwmPinPico
    InputPwmPinPico(18, duty=0.08).start()
    assert pico.serial.setup_dicts() == [{'input_pins': {'GP18': {
        'mode': 'PWM_IN', 'duty_center': 0.08}}}]


def recorder(made, mode):
    """ A fake firmware pin class that stores its keyword arguments in
    made[mode]. """
    return lambda gpio, **kw: made.setdefault(mode, MagicMock(kw=kw))


def test_firmware_uses_the_keys_the_pi_sends(firmware, pico, monkeypatch):
    from donkeycar.parts.pins import InputPwmPinPico, PwmPinPico
    PwmPinPico(15).start(duty=0.07)
    InputPwmPinPico(18, duty=0.08).start()
    made = {}
    monkeypatch.setattr(firmware, 'PWMOut', recorder(made, 'PWM'))
    monkeypatch.setattr(firmware, 'PWMIn', recorder(made, 'PWM_IN'))
    pin_dicts = [(name, pin_dict) for setup in pico.serial.setup_dicts()
                 for pins in setup.values() for name, pin_dict in pins.items()]
    for name, pin_dict in pin_dicts:
        firmware.pin_from_dict(name, pin_dict)
    assert made['PWM'].kw['duty_cycle'] == 0.07
    assert made['PWM_IN'].kw['duty'] == 0.08


def test_pi_ignores_a_pin_it_has_not_set_up(pico):
    pico.setup_input_pin('GP2', mode='PULSE_IN', maxlen=10)
    pico._update_receive_dict({'GP2': [700], 'GP19': 0.09, 'GP28': 60254})
    assert pico.receive_dict == {'GP2': [700]}


@pytest.mark.parametrize('gpio, mode, value', [
    ('GP28', 'ANALOG_IN', 60254), ('GP2', 'PULSE_IN', [700])])
def test_pi_ignores_a_removed_pin(pico, gpio, mode, value):
    pico.setup_input_pin(gpio, mode=mode)
    pico.remove_pin(gpio)
    pico._update_receive_dict({gpio: value})
    assert pico.receive_dict == {}
    assert gpio not in pico.pulse_in_pins


def test_firmware_stops_reporting_a_removed_input_pin(firmware):
    port = MagicMock()
    pin = MagicMock(get_value=MagicMock(return_value=0.09))
    pulse = MagicMock(get_value=MagicMock(return_value=[700]))
    input_pins = {'GP19': pin, 'GP2': pulse}
    firmware.write(port, input_pins, MagicMock())
    del input_pins['GP19']
    firmware.write(port, input_pins, MagicMock())
    sent = [json.loads(c.args[0].decode()) for c in port.write.call_args_list]
    assert sent == [{'GP19': 0.09, 'GP2': [700]}, {'GP2': [700]}]


def test_pulse_in_pulses_accumulate_across_messages_and_clear_on_read(pico):
    pico.setup_input_pin('GP2', mode='PULSE_IN', maxlen=10)
    pico.setup_input_pin('GP28', mode='ANALOG_IN')
    pico._update_receive_dict({'GP2': [700, 800], 'GP28': 1})
    pico._update_receive_dict({'GP2': [900], 'GP28': 2})
    pico._update_receive_dict({'GP2': []})
    assert pico.receive_dict == {'GP2': [700, 800, 900], 'GP28': 2}
    assert pico.read('GP2') == [700, 800, 900]
    assert pico.read('GP2') == []
    pico._update_receive_dict({'GP2': [1000]})
    assert pico.read('GP2') == [1000]
    assert pico.read('GP28') == 2



def test_firmware_write_sends_each_pulse_list_and_returns_bytes_sent(firmware):
    port = MagicMock()
    port.write.side_effect = len
    pulse = MagicMock(get_value=MagicMock(side_effect=[[700], [800]]))
    input_pins = {'GP2': pulse}
    sent = [firmware.write(port, input_pins, MagicMock()) for _ in range(2)]
    lines = [c.args[0] for c in port.write.call_args_list]
    assert [json.loads(line.decode()) for line in lines] == [
        {'GP2': [700]}, {'GP2': [800]}]
    assert sent == [len(line) for line in lines]
