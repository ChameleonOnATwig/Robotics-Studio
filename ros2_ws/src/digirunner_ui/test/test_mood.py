"""Unit tests for choose_face (no ROS or display needed)."""

from digirunner_ui.face import FURIOUS_RED, RED, TEAL
from digirunner_ui.mood import choose_face, UiState


def face(**kw):
    s = UiState(last_activity=100.0, **kw)
    return choose_face(s, 100.0)


def test_idle_is_neutral_then_sleepy():
    assert face()[0] == 'neutral'
    assert choose_face(UiState(last_activity=0.0), 100.0)[0] == 'sleepy'


def test_walking_shows_step():
    assert face(walking=True, step=4) == ('focused', TEAL, 'step 4')


def test_fall_beats_everything_then_turns_sad():
    s = {'walking': True, 'battery_low': True, 'tap_until': 200.0, 'furious_until': 200.0}
    assert face(fallen_since=95.0, **s) == ('dizzy', RED, 'fallen')
    assert face(fallen_since=70.0, **s)[0] == 'sad'
    assert face(fallen_since=0.0, **s)[0] == 'furious'      # fall face over after 60 s


def test_priorities():
    assert face(furious_until=101.0, not_ready_until=101.0) == ('furious', FURIOUS_RED, '')
    assert face(not_ready_until=101.0, tap_until=101.0) == ('unimpressed', TEAL, 'not ready')
    assert face(tap_until=101.0, battery_low=True)[0] == 'happy'
    assert face(battery_low=True, walking=True) == ('sleepy', TEAL, 'LOW BATTERY')


def test_after_walk():
    assert face(finished_at=99.0, finished_ok=True) == ('happy', TEAL, 'done')
    assert face(finished_at=99.0, finished_ok=False) == ('sad', TEAL, 'stopped')
    assert face(finished_at=90.0)[0] == 'neutral'
