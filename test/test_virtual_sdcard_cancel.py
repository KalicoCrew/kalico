from klippy import gcode
from klippy.extras import virtual_sdcard


class _FakeReactor:
    NOW = 0.0
    NEVER = 9999999999999999.0

    def monotonic(self):
        return 100.0

    def unregister_timer(self, timer):
        pass

    def pause(self, waketime):
        pass


class _FakeMutex:
    def test(self):
        return False


class _FakeTemplate:
    def render(self):
        return "CANCEL_PRINT"


class _FakePrintStats:
    def __init__(self):
        self.events = []

    def note_start(self):
        self.events.append("start")

    def note_cancel(self):
        self.events.append("cancel")

    def note_error(self, msg):
        self.events.append("error")

    def note_pause(self):
        self.events.append("pause")

    def note_complete(self):
        self.events.append("complete")


class _FakeProvider:
    def reset(self):
        pass

    def get_stats(self, eventtime):
        return True, "sd_pos=0"

    def handle_shutdown(self):
        pass


class _FakeGCode:
    error = gcode.CommandError

    def __init__(self, sd, during_cancel):
        self.sd = sd
        self.during_cancel = during_cancel
        self.responses = []

    def get_mutex(self):
        return _FakeMutex()

    def respond_raw(self, msg):
        self.responses.append(msg)

    def run_script(self, script):
        if script == "CANCEL_PRINT":
            # on_error_gcode: cancels the print from inside work_handler
            self.sd.do_cancel()
            # Timers (stats) and shutdown analysis can run while the
            # on_error script yields to the reactor. work_handler swallows
            # on_error exceptions, so record them here for the test.
            try:
                self.during_cancel(self.sd)
            except Exception as e:
                self.sd.test_errors.append(e)
            return
        raise gcode.CommandError("No trigger on probe after full movement")


def _make_sd(during_cancel):
    sd = virtual_sdcard.VirtualSD.__new__(virtual_sdcard.VirtualSD)
    sd.reactor = _FakeReactor()
    sd.print_stats = _FakePrintStats()
    sd.gcode = _FakeGCode(sd, during_cancel)
    sd.on_error_gcode = _FakeTemplate()
    sd.gcode_provider = _FakeProvider()
    sd.gcode_lines = iter(["PROBE"])
    sd.current_line = ""
    sd.must_pause_work = sd.cmd_from_sd = False
    sd.work_timer = object()
    sd.test_errors = []
    return sd


def test_stats_during_on_error_cancel():
    seen = []

    def during_cancel(sd):
        # work_timer is still set: work_handler has not returned yet
        assert sd.work_timer is not None
        assert sd.gcode_provider is None
        seen.append(sd.stats(100.0))

    sd = _make_sd(during_cancel)
    sd.work_handler(100.0)
    assert sd.test_errors == []
    assert seen == [(False, "")]
    assert sd.work_timer is None
    assert sd.print_stats.events == ["start", "cancel", "error"]


def test_analyze_shutdown_during_on_error_cancel():
    def during_cancel(sd):
        sd._handle_analyze_shutdown("Command request", {})
        assert sd.must_pause_work

    sd = _make_sd(during_cancel)
    sd.work_handler(100.0)
    assert sd.test_errors == []
    assert sd.work_timer is None


def test_stats_with_active_provider():
    sd = _make_sd(lambda sd: None)
    assert sd.stats(100.0) == (True, "sd_pos=0")
