"""
DriveMode and UserPilotCondition, which decide whether the user or the
pilot drives.
"""
import pytest

from donkeycar.parts.drive_mode import DriveMode, UserPilotCondition


@pytest.mark.parametrize('mode, expected', [
    ('user', (0.1, 0.2)),
    ('local_angle', (0.5, 0.2)),
    ('local', (0.5, 0.6 * 0.5)),
])
def test_drive_mode_chooses_by_mode(mode, expected):
    assert DriveMode(ai_throttle_mult=0.5).run(mode, 0.1, 0.2, 0.5, 0.6) \
        == pytest.approx(expected)


def test_a_missing_pilot_value_is_zero():
    assert DriveMode().run('local', 0.1, 0.2, None, None) == (0.0, 0.0)
    assert DriveMode().run('local_angle', 0.1, 0.2, None, None) == (0.0, 0.2)


def test_user_mode_runs_the_user_parts_and_shows_the_user_image():
    condition = UserPilotCondition(show_pilot_image=True)
    assert condition.run('user', 'user image', 'pilot image') \
        == (True, False, 'user image')


@pytest.mark.parametrize('show_pilot_image, image', [
    (True, 'pilot image'), (False, 'user image')])
def test_pilot_mode_shows_the_image_asked_for(show_pilot_image, image):
    condition = UserPilotCondition(show_pilot_image=show_pilot_image)
    assert condition.run('local', 'user image', 'pilot image') \
        == (False, True, image)
