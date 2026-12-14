#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
How complete.py wires StopVehicle, run through a real drive loop.

The template decides between a button gesture and an axis chord from what
the behavior map binds, and getting that wrong is not a button that does
nothing: a released trigger reads -1.0, which is true, so a chord wired the
button way stops the car on the first pass.

The Yaml classes run the same tests on common/stop_vehicle.yaml, the
include of the car yaml files, which ends the loop by writing user/stop.
"""

import os
import tempfile
import unittest

import donkeycar as dk
from donkeycar.assembly.builder import CarBuilder
from donkeycar.parts.controls import mapping as behaviors
from donkeycar.parts.controls.events import format_axis_key, format_button_key
from donkeycar.parts.controls.factory import _press
from donkeycar.templates.complete import _add_stop_vehicle


class Config:
    def __init__(self, behavior_map) -> None:
        self.CONTROLLER_TYPE = 'custom'
        self.CONTROLLER_BEHAVIOR_MAP = behavior_map
        # the loop settings a car yaml file is built with
        self.DRIVE_LOOP_HZ = 20
        self.MAX_LOOPS = None


STOP_VEHICLE_CAR = """
parts:
  - include: common/stop_vehicle.yaml
"""


TRIGGERS = {
    behaviors.STOP_VEHICLE: format_axis_key('right_trigger'),
    behaviors.STOP_VEHICLE_MODIFIER: format_axis_key('left_trigger'),
}

BUTTONS = {
    behaviors.STOP_VEHICLE: _press('xbox'),
    behaviors.STOP_VEHICLE_MODIFIER: format_button_key('view'),
}


def vehicle_for(behavior_map) -> dk.vehicle.Vehicle:
    V = dk.vehicle.Vehicle()
    _add_stop_vehicle(V, Config(behavior_map))
    return V


def yaml_vehicle_for(behavior_map) -> dk.vehicle.Vehicle:
    """ The vehicle of a car yaml file that includes the stop vehicle. """
    with tempfile.TemporaryDirectory() as car_dir:
        car_file = os.path.join(car_dir, 'car.yaml')
        with open(car_file, 'w') as f:
            f.write(STOP_VEHICLE_CAR)
        return CarBuilder(Config(behavior_map), car_file).build().vehicle


def is_stopped(V) -> bool:
    """ Whether the loop ends after this pass, as Vehicle.start() checks. """
    return V.on is False or bool(V.mem.get(['user/stop'])[0])


def one_pass(V, stop=None, modifier=None) -> None:
    """
    One pass of the loop, with the behaviors as BehaviorEventMapper would
    have published them.  It publishes nothing for an untouched control.
    """
    V.mem[behaviors.STOP_VEHICLE] = stop
    V.mem[behaviors.STOP_VEHICLE_MODIFIER] = modifier
    V.update_parts()


class TestBothTriggers(unittest.TestCase):

    vehicle_for = staticmethod(vehicle_for)

    def test_squeezing_both_stops_the_car(self):
        V = self.vehicle_for(TRIGGERS)

        one_pass(V, stop=1.0, modifier=1.0)

        assert is_stopped(V)

    def test_released_triggers_do_not_stop_the_car(self):
        V = self.vehicle_for(TRIGGERS)

        one_pass(V, stop=-1.0, modifier=-1.0)

        assert not is_stopped(V)

    def test_one_trigger_does_not_stop_the_car(self):
        V = self.vehicle_for(TRIGGERS)

        one_pass(V, stop=1.0, modifier=-1.0)
        one_pass(V, stop=-1.0, modifier=1.0)

        assert not is_stopped(V)

    def test_either_order(self):
        for first in ('stop', 'modifier'):
            V = self.vehicle_for(TRIGGERS)
            one_pass(V, **{first: 1.0})
            assert not is_stopped(V)
            one_pass(V, stop=1.0, modifier=1.0)
            assert is_stopped(V), f'{first} first'

    def test_untouched_triggers_do_not_stop_the_car(self):
        V = self.vehicle_for(TRIGGERS)

        one_pass(V)

        assert not is_stopped(V)


class TestButtonGesture(unittest.TestCase):
    """
    The existing way, unchanged.
    """

    vehicle_for = staticmethod(vehicle_for)

    def test_press_while_holding_stops_the_car(self):
        V = self.vehicle_for(BUTTONS)

        one_pass(V, stop=12.5, modifier=1)

        assert is_stopped(V)

    def test_press_without_holding_does_not(self):
        V = self.vehicle_for(BUTTONS)

        one_pass(V, stop=12.5, modifier=0)

        assert not is_stopped(V)


UNBOUND = {behaviors.STEERING: format_axis_key('left_stick_horz')}


class TestUnbound(unittest.TestCase):

    def test_nothing_bound_adds_nothing(self):
        V = vehicle_for(UNBOUND)

        assert V.parts == []


class TestBothTriggersYaml(TestBothTriggers):
    vehicle_for = staticmethod(yaml_vehicle_for)


class TestButtonGestureYaml(TestButtonGesture):
    vehicle_for = staticmethod(yaml_vehicle_for)


class TestUnboundYaml(unittest.TestCase):
    """
    A car yaml file has the parts whether or not the map binds the
    behavior, since its parts do not depend on the map; unbound, the
    behaviors are never published, so they never stop the car.
    """

    def test_nothing_bound_never_stops(self):
        V = yaml_vehicle_for(UNBOUND)

        one_pass(V)
        one_pass(V)

        assert not is_stopped(V)


if __name__ == '__main__':
    unittest.main()
