"""Choose which face to show. Pure function of the UI's state, so it can be unit-tested."""

from dataclasses import dataclass

from digirunner_ui.face import FURIOUS_RED, RED, TEAL

DIZZY_SECONDS = 10.0     # after a fall: dizzy red X eyes, then sad
SAD_SECONDS = 60.0
HAPPY_SECONDS = 3.0      # after a walk finishes
SLEEP_AFTER = 60.0       # idle this long -> sleepy


@dataclass
class UiState:
    """Everything the face depends on (times are time.monotonic() seconds)."""

    fallen_since: float = None      # robot_mode said 'fallen' or 'fault'
    furious_until: float = 0.0      # tapped too many times
    tap_until: float = 0.0          # single tap -> happy
    not_ready_until: float = 0.0    # Start pressed but no /walk server
    battery_low: bool = False
    walking: bool = False
    step: int = 0
    finished_at: float = None       # when the last walk ended
    finished_ok: bool = True
    last_activity: float = 0.0


def choose_face(s, now):
    """Return (mood, colour, caption) for UiState s at time now. Most important first."""
    if s.fallen_since is not None:
        since = now - s.fallen_since
        if since < DIZZY_SECONDS:
            return 'dizzy', RED, 'fallen'
        if since < SAD_SECONDS:
            return 'sad', TEAL, 'fallen'
    if now < s.furious_until:
        return 'furious', FURIOUS_RED, ''
    if now < s.not_ready_until:
        return 'unimpressed', TEAL, 'not ready'
    if now < s.tap_until:
        return 'happy', TEAL, ''
    if s.battery_low:
        return 'sleepy', TEAL, 'LOW BATTERY'
    if s.walking:
        return 'focused', TEAL, f'step {s.step}'
    if s.finished_at is not None and now - s.finished_at < HAPPY_SECONDS:
        return ('happy', TEAL, 'done') if s.finished_ok else ('sad', TEAL, 'stopped')
    if now - s.last_activity > SLEEP_AFTER:
        return 'sleepy', TEAL, ''
    return 'neutral', TEAL, ''
