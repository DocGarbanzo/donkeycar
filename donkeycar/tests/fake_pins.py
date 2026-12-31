"""
A PCA9685 pwm pin that records its duty cycles instead of driving a board,
so cars with servo and ESC drive trains can run on any computer.
"""
import pytest

from donkeycar.parts import pins


class FakePwmPin:
    """ Stands in for pins.PwmPinPCA9685; keeps every pin it makes. """
    made: dict[int, 'FakePwmPin'] = {}

    def __init__(self, pin_number, i2c_bus, i2c_address, frequency_hz=60):
        self.duties: list[float] = []
        FakePwmPin.made[pin_number] = self

    def start(self, duty=0):
        pass

    def stop(self):
        pass

    def duty_cycle(self, duty):
        self.duties.append(duty)

    def pulses(self) -> list[int]:
        """ The 12 bit pulses this pin was set to, in order. """
        return [round(duty * 4095) for duty in self.duties]


@pytest.fixture
def fake_pca9685(monkeypatch):
    """ Replace the PCA9685 pin by FakePwmPin; give its pins by number. """
    FakePwmPin.made = {}
    monkeypatch.setattr(pins, 'PwmPinPCA9685', FakePwmPin)
    return FakePwmPin.made
