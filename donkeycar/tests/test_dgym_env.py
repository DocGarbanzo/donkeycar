"""
Tests for DonkeyGymEnv.update() with a fake gymnasium environment
(gymnasium and gym_donkeycar are replaced in sys.modules).
"""
import importlib
import sys
import types

import pytest

# Observations returned by the fake env: reset, then one per step.
RESET_OBS = 'reset-frame'
STEP_OBS = ['frame-1', 'frame-2']
RESET_INFO = {'from': 'reset'}
STEP_INFO = [{'pos': (1., 2., 3.), 'speed': 1.5, 'cte': 0.25},
             {'pos': (4., 5., 6.), 'speed': 2.5, 'cte': 0.5}]
# Delay in milliseconds for the delayed-frame test, and the fake clock
# increment per step in seconds; the clock step exceeds the delay.
DELAY_MS = 500
CLOCK_STEP_S = 1.0


class FakeEnv:
    def __init__(self, terminated=False, truncated=False):
        self.terminated = terminated
        self.truncated = truncated
        self.steps = 0
        self.actions = []
        self.owner = None

    def reset(self):
        return RESET_OBS, RESET_INFO

    def step(self, action):
        self.actions.append(action)
        i = self.steps
        self.steps += 1
        if self.steps >= self.owner_steps:
            self.owner.running = False
        return (STEP_OBS[i], 1.0, self.terminated, self.truncated,
                STEP_INFO[i])

    owner_steps = 1

    def close(self):
        pass


@pytest.fixture
def dgym(monkeypatch):
    env = FakeEnv()
    gym = types.ModuleType('gymnasium')
    gym.make = lambda name, conf=None: env
    monkeypatch.setitem(sys.modules, 'gymnasium', gym)
    monkeypatch.setitem(sys.modules, 'gym_donkeycar',
                        types.ModuleType('gym_donkeycar'))
    monkeypatch.delitem(sys.modules, 'donkeycar.parts.dgym', raising=False)
    module = importlib.import_module('donkeycar.parts.dgym')
    module.fake_env = env
    return module


def make(dgym, steps=1, **kwargs):
    dgym.fake_env.owner_steps = steps
    gym_env = dgym.DonkeyGymEnv('remote', **kwargs)
    dgym.fake_env.owner = gym_env
    return gym_env


def test_init_takes_frame_from_reset_tuple(dgym):
    env = make(dgym)
    assert env.frame == RESET_OBS
    assert env.done is False


@pytest.mark.parametrize('terminated, truncated, expected', [
    (False, False, False), (True, False, True),
    (False, True, True), (True, True, True)])
@pytest.mark.parametrize('delay', [0, DELAY_MS])
def test_update_sets_frame_info_done(dgym, terminated, truncated, expected,
                                     delay):
    dgym.fake_env.terminated = terminated
    dgym.fake_env.truncated = truncated
    env = make(dgym, delay=delay)
    env.action = [0.5, 0.25, 0.0]
    env.update()
    # with a delay the new frame is only shown once it is old enough
    assert env.frame == (STEP_OBS[0] if delay == 0 else RESET_OBS)
    assert env.info == STEP_INFO[0]
    assert env.done is expected
    assert dgym.fake_env.actions == [[0.5, 0.25, 0.0]]


def test_no_delay_does_not_buffer(dgym):
    env = make(dgym, delay=0)
    env.update()
    assert env.buffer == []


def test_delay_shows_frame_only_after_delay_passed(dgym, monkeypatch):
    clock = iter([i * CLOCK_STEP_S for i in range(10)])
    monkeypatch.setattr(dgym.time, 'time', lambda: next(clock))
    env = make(dgym, steps=2, delay=DELAY_MS)
    env._step()
    # first frame is brand new: still the reset frame, but info is current
    assert env.frame == RESET_OBS
    assert env.info == STEP_INFO[0]
    assert [b[1] for b in env.buffer] == [STEP_OBS[0]]
    env._step()
    # CLOCK_STEP_S > delay, so frame-1 is released; frame-2 stays buffered
    assert env.frame == STEP_OBS[0]
    assert env.info == STEP_INFO[1]
    assert [b[1] for b in env.buffer] == [STEP_OBS[1]]


def test_update_runs_until_shutdown_flag(dgym):
    env = make(dgym, steps=2)
    env.update()
    assert dgym.fake_env.steps == 2
    assert env.frame == STEP_OBS[1]


def test_run_threaded_reports_done_and_position(dgym):
    dgym.fake_env.terminated = True
    env = make(dgym, record_location=True, record_laps=True)
    env.update()
    out = env.run_threaded(0.1, 0.2)
    assert out[0] == STEP_OBS[0]
    assert out[1:4] == [STEP_INFO[0]['pos'], 1.5, 0.25]
    assert out[-1] is True
