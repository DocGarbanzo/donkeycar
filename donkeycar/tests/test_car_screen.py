"""
The car screen of the UI starts donkey drive over ssh and stops it by the
process id that donkey drive logs.
"""
import io
from types import SimpleNamespace

from donkeycar.management.ui import car_screen
from donkeycar.management.ui.car_screen import CarScreen, pid_in


def test_pid_in_finds_the_logged_process_id():
    line = '2026-12-15 10:00:00 [INFO] donkeycar.assembly.drive drive: ' \
           'PID: 4321\n'
    assert pid_in(line) == 4321
    assert pid_in('Starting car car.yaml\n') is None


def test_drive_keeps_the_pid_of_the_car(monkeypatch):
    output = 'Starting car car.yaml\nx [INFO] drive: PID: 77\nmore\n'
    monkeypatch.setattr(car_screen, 'Popen', lambda *a, **k:
                        SimpleNamespace(stdout=io.StringIO(output)))
    screen = SimpleNamespace(
        pid=None, car_dir='~/mycar',
        config=SimpleNamespace(PI_USERNAME='pi', PI_HOSTNAME='car'),
        ids=SimpleNamespace(pilot_spinner=SimpleNamespace(text='No pilot')))
    CarScreen.drive(screen)
    assert screen.pid == 77
