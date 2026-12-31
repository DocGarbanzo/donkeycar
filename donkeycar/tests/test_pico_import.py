"""
Importing donkeycar.parts.pico must not open the Pico's serial port: `donkey
parts` imports every module of donkeycar.parts, and on the car that import
would disturb a car command that talks to the Pico. The Pico is opened only
when a Pico pin is made.
"""
import importlib
import sys

import pytest
import serial

import donkeycar.parts

from donkeycar.assembly import part_list

PICO_MODULE = 'donkeycar.parts.pico'
# Any GPIO number of the Pico, the pin number is not used by this test
ANY_PIN = 15
# GP26 is one of the three analog inputs of the Pico (26, 27, 28)
ANALOG_PIN = 26


@pytest.fixture
def opened_ports(monkeypatch):
    """ The ports that serial.Serial was asked to open, with pico.py not
    imported yet, so that the next import runs its module code again. """
    ports = []

    def refuse(port, *args, **kwargs):
        ports.append(port)
        raise serial.SerialException(f'no port {port} in this test')

    monkeypatch.setattr(serial, 'Serial', refuse)
    monkeypatch.delitem(sys.modules, PICO_MODULE, raising=False)
    monkeypatch.delattr(donkeycar.parts, 'pico', raising=False)
    return ports


def test_import_opens_no_serial_port(opened_ports):
    importlib.import_module(PICO_MODULE)
    assert opened_ports == []


def test_donkey_parts_listing_opens_no_serial_port(opened_ports):
    listed = part_list.list_module('pico')
    assert listed.error == ''
    assert 'pico.OdometerPico' in [e.type for e in listed.entries]
    assert opened_ports == []


@pytest.fixture
def pico_made(monkeypatch):
    """ The Picos made by create_pico, with no Pico opened before. """
    pico = importlib.import_module(PICO_MODULE)
    made = []
    monkeypatch.setattr(pico, 'instance', None)
    monkeypatch.setattr(pico, 'create_pico',
                        lambda port=None: made.append(object()) or made[-1])
    return made


@pytest.mark.parametrize('pin_class_name, pin_number', [
    ('InputPinPico', ANY_PIN),
    ('AnalogInputPinPico', ANALOG_PIN),
    ('OutputPinPico', ANY_PIN),
    ('InputPwmPinPico', ANY_PIN),
    ('PwmPinPico', ANY_PIN),
    ('PulseInPinPico', ANY_PIN),
    ('PulseInPinCounter', ANY_PIN),
])
def test_pico_pin_opens_the_pico_at_first_use(pico_made, pin_class_name,
                                              pin_number):
    from donkeycar.parts import pins
    pin_class = getattr(pins, pin_class_name)
    first = pin_class(pin_number)
    second = pin_class(pin_number)
    assert len(pico_made) == 1
    assert first.pico is pico_made[0]
    assert second.pico is pico_made[0]


def test_get_pico_without_pico_is_none(monkeypatch):
    pico = importlib.import_module(PICO_MODULE)
    monkeypatch.setattr(pico, 'instance', None)
    monkeypatch.setattr(serial, 'Serial', lambda *a, **k: (_ for _ in ())
                        .throw(serial.SerialException('no port')))
    assert pico.get_pico() is None
