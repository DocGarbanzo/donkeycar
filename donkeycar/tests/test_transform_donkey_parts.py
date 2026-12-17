"""
Unit tests of the parts that the donkey3 and donkey5 templates defined
inline and that now live in donkeycar.parts.transform, and of the
donkeycar logger function in donkeycar.parts.logger.
"""
import logging

import pytest

from donkeycar.parts.logger import donkeycar_logger
from donkeycar.tests.yaml_car_fakes import keep_log_level  # noqa: F401
from donkeycar.parts.drive_mode import DriveMode
from donkeycar.parts.transform import (Combiner, LapPct, LatchedModeToggle,
                                       OnOff, SliderSorter)


def test_combiner_is_true_for_the_signal_in_user_mode():
    combiner = Combiner()
    assert [combiner.run(signal, mode) for signal, mode in
            [(True, 0), (True, 1), (False, 0)]] == [True, False, False]


def test_slider_sorter_sorts_values_by_slider_name():
    sorter = SliderSorter(lap_pct=[0.5, 0.5, 0.5])
    assert sorter.run({}) == [0.5, 0.5, 0.5]
    assert sorter.run({'s2': 0.2, 's1': 0.1, 's3': 0.3}) == [0.1, 0.2, 0.3]
    # without new values it keeps the last ones
    assert sorter.run(None) == [0.1, 0.2, 0.3]


def test_latched_mode_toggle_toggles_on_each_change():
    toggle = LatchedModeToggle()
    modes = [toggle.run(changed) for changed in
             [False, True, False, True, True]]
    assert modes == [0, 1, 1, 0, 1]


def test_lap_pct_draws_new_values_every_40_loops(monkeypatch):
    draws = iter([0.1, 0.2, 0.3, 0.4])
    monkeypatch.setattr('donkeycar.parts.transform.random.random',
                        lambda: next(draws))
    lap_pct = LapPct(lap_pct=[0.5, 0.5, 0.5])
    values = [lap_pct.run(lap=0) for _ in range(41)]
    assert values[0] == values[39] == [-1, 0.1, 0.2]
    assert values[40] == [-1, 0.3, 0.4]


def test_drive_mode_chooses_by_user_mode():
    drive_mode = DriveMode(ai_throttle_mult=0.5)
    assert drive_mode.run('user', 0.1, 0.2, 0.3, 0.4) == (0.1, 0.2)
    assert drive_mode.run('local_angle', 0.1, 0.2, 0.3, 0.4) == (0.3, 0.2)
    assert drive_mode.run('local', 0.1, 0.2, 0.3, 0.4) == (0.3, 0.2)
    assert drive_mode.run('local', 0.1, 0.2, None, None) == (0.0, 0.0)


def test_on_off_switches_mode_and_signals_lap_and_wipe():
    on_off = OnOff()
    outputs = [on_off.run() for _ in range(400)]
    assert outputs[238] == (0, False, False)
    assert outputs[239] == (0, True, False)
    assert outputs[279] == (0, False, True)
    assert outputs[399] == (1, False, False)


def test_donkeycar_logger_sets_the_package_level(keep_log_level):
    assert donkeycar_logger('DEBUG') is keep_log_level
    assert keep_log_level.level == logging.DEBUG


def test_donkeycar_logger_without_a_level_keeps_the_level(keep_log_level):
    keep_log_level.setLevel(logging.ERROR)
    assert donkeycar_logger() is keep_log_level
    assert donkeycar_logger(None) is keep_log_level
    assert keep_log_level.level == logging.ERROR


def test_lap_pct_needs_a_list_of_three_values():
    for bad in ([0.1, 0.2], (0.1, 0.2, 0.3)):
        with pytest.raises(AssertionError, match='len 3'):
            LapPct(lap_pct=bad)


def test_drive_mode_scales_only_the_pilot_throttle():
    drive_mode = DriveMode(ai_throttle_mult=0.5)
    assert drive_mode.run('local', 0.1, 0.9, 0.3, -0.4) == (0.3, -0.2)
    assert DriveMode().run('local', 0.1, 0.9, 0.3, 0.4) == (0.3, 0.4)
