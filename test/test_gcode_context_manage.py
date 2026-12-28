import pytest

from klippy.gcode import GCodeContext


class Context(GCodeContext):
    def __init__(self, owned=False):
        self.owned = owned
        self.released = 0

    def owns_mutex(self):
        return self.owned

    def acquire_mutex(self):
        self.owned = True

    def release_mutex(self):
        self.owned = False
        self.released += 1


def test_mutex_taken_inside_is_released():
    context = Context()
    with context.manage() as managed:
        assert managed is context
        context.acquire_mutex()
    assert context.released == 1


def test_mutex_not_taken_is_not_released():
    context = Context()
    with context.manage():
        pass
    assert context.released == 0


def test_mutex_held_before_is_kept():
    context = Context(owned=True)
    with context.manage():
        with context.manage():
            pass
    assert context.owned and context.released == 0


def test_only_the_outer_level_releases():
    context = Context()
    with context.manage():
        context.acquire_mutex()
        with context.manage():
            pass
        assert context.owned
    assert context.released == 1


def test_an_error_releases_and_is_passed_on():
    context = Context()
    with pytest.raises(ValueError):
        with context.manage():
            context.acquire_mutex()
            raise ValueError()
    assert context.released == 1
