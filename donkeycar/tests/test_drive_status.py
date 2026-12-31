"""
The status LED logic and the record tracker of the complete car.
"""
import pytest

from donkeycar.parts.drive_status import (
    LED_ON, LedConditionLogic, RecordTracker, record_alert_color)

LED = (0, 0, 1)
RELOADED = (100, 0, 0)
BEHAVIOR_COLORS = [(0, 10, 0), (10, 0, 0)]
LOC_COLORS = [(1, 2, 3), (4, 5, 6)]
ALERT_COLORS = [(0, (1, 1, 1)), (3000, (5, 5, 5)), (5000, (5, 2, 0))]


def led(model_type='linear'):
    return LedConditionLogic(LED, RELOADED, 0.4, BEHAVIOR_COLORS,
                             LOC_COLORS, model_type)


@pytest.mark.parametrize('mode, recording, expected', [
    ('user', False, (1, LED)),
    ('local_angle', False, (0.5, LED)),
    ('local', False, (0.1, LED)),
    ('other', False, (0, LED)),
    ('local', True, (LED_ON, LED)),
])
def test_blink_rate_by_mode_and_recording(mode, recording, expected):
    assert led().run(mode, recording, 0, None, False, None) == expected


def test_the_location_comes_first():
    assert led().run('user', True, (5, 5, 5), 1, True, 1) \
        == (LED_ON, (4, 5, 6))


def test_a_reloaded_model_comes_before_an_alert():
    assert led().run('user', True, (5, 5, 5), 1, True, None) \
        == (0.1, RELOADED)


def test_an_alert_blinks_in_its_color():
    assert led().run('user', True, (5, 2, 0), None, False, None) \
        == (0.4, (5, 2, 0))


def test_behavior_colors_only_for_a_behavior_model():
    assert led('behavior').run('user', False, 0, 1, False, None) \
        == (LED_ON, (10, 0, 0))
    assert led('linear').run('user', False, 0, 1, False, None) == (1, LED)


@pytest.mark.parametrize('count, color', [
    (10, (1, 1, 1)), (3000, (5, 5, 5)), (4999, (5, 5, 5)), (6000, (5, 2, 0))])
def test_record_alert_color(count, color):
    assert record_alert_color(count, ALERT_COLORS) == color


def test_the_tracker_alerts_for_a_while_after_every_alert_count():
    tracker = RecordTracker(alert_count=100, alert_cycles=2,
                            alert_colors=ALERT_COLORS)
    alerts = [tracker.run(n) for n in (99, 100, 100, 100, 101)]
    # 100 // 100 * 2 cycles, counted down on the run that started it
    assert alerts == [0, (1, 1, 1), 0, 0, 0]


def test_no_count_no_alert():
    tracker = RecordTracker(100, 2, ALERT_COLORS)
    assert tracker.run(None) == 0


def test_show_count_alerts_now(capsys):
    tracker = RecordTracker(alert_count=100, alert_cycles=3,
                            alert_colors=ALERT_COLORS)
    tracker.run(250)
    assert tracker.run(250) == 0
    assert tracker.run(250, show_count=1.5) == (1, 1, 1)
    assert tracker.run(250) == (1, 1, 1)


def test_the_count_is_printed_every_ten_records(capsys):
    tracker = RecordTracker(100, 2, ALERT_COLORS)
    for count in (9, 10, 11, 20):
        tracker.run(count)
    assert capsys.readouterr().out.splitlines() == [
        'recorded 10 records', 'recorded 20 records']
