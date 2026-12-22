"""
Tests of class checks: a part class with a class method check(cfg) refuses
a configuration while the car is planned, before any part is made.
"""
import pytest

from donkeycar.assembly.builder import CarBuilder
from donkeycar.tests.test_car_builder import (  # noqa: F401 (fixtures)
    car_dir, cfg, write)

CHECKS = 'donkeycar.tests.test_part_checks'
REFUSAL = 'CHECK_SETTING must not be bad'


class Checked:
    """ A part whose class refuses CHECK_SETTING = 'bad'. """
    made = []
    checked = []

    def __init__(self):
        Checked.made.append(self)

    @classmethod
    def check(cls, cfg):
        cls.checked.append(cfg)
        if getattr(cfg, 'CHECK_SETTING', None) == 'bad':
            raise ValueError(REFUSAL)

    def run(self):
        return None


class InstanceCheck:
    """ A part with an instance method check, which is no class check. """
    def check(self, fix=False):
        raise AssertionError('an instance method must not be called')

    def run(self):
        return None


@pytest.fixture(autouse=True)
def clear_records():
    Checked.made.clear()
    Checked.checked.clear()


def car_with_check(car_dir, enable='true'):
    return write(car_dir / 'car.yaml', f"""
        parts:
          - type: {CHECKS}.InstanceCheck
          - type: {CHECKS}.Checked
            name: checked_part
            enable: {enable}
        """)


def test_a_failing_check_stops_the_plan_before_any_part_is_made(cfg,
                                                                car_dir):
    cfg.CHECK_SETTING = 'bad'
    car = car_with_check(car_dir)
    with pytest.raises(ValueError) as caught:
        CarBuilder(cfg, car).build()
    assert str(caught.value) == f'{car}: part checked_part: {REFUSAL}'
    assert Checked.made == []
    assert Checked.checked == [cfg]


def test_a_passing_check_is_called_once_with_the_config(cfg, car_dir):
    cfg.CHECK_SETTING = 'good'
    plan = CarBuilder(cfg, car_with_check(car_dir)).plan()
    assert [p.name for p in plan.parts] == ['InstanceCheck', 'checked_part']
    assert Checked.checked == [cfg]
    assert Checked.made == []


def test_the_check_of_a_disabled_part_is_not_called(cfg, car_dir):
    cfg.CHECK_SETTING = 'bad'
    plan = CarBuilder(cfg, car_with_check(car_dir, 'false')).plan()
    assert [p.name for p in plan.parts] == ['InstanceCheck']
    assert Checked.checked == []
