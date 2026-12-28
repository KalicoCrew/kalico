from klippy.extras import resonance_tester


class _FakeGCmd:
    def get_int(self, name, default=None, **kwargs):
        return default

    def respond_info(self, msg):
        pass

    def run_script(self, script):
        pass


class _FakeGCode:
    def respond_info(self, msg):
        pass


class _FakeReactor:
    def monotonic(self):
        return 0.0

    def pause(self, waketime):
        pass


class _FakeToolhead:
    def __init__(self):
        self.commanded_pos = [100.0, 100.0, 20.0, 0.0]
        self.visited = []
        self.manual_move_handlers = []

    def get_position(self):
        return list(self.commanded_pos)

    def get_status(self, eventtime):
        return {
            "max_accel": 3000.0,
            "minimum_cruise_ratio": 0.5,
            "max_velocity": 300.0,
        }

    def get_kinematics(self):
        return object()

    def set_max_velocities(self, *args):
        pass

    def limit_next_junction_speed(self, speed):
        pass

    def move(self, newpos, speed):
        self.commanded_pos = list(newpos)
        self.visited.append(list(newpos))

    def manual_move(self, coord, speed):
        # Like the real toolhead, notify listeners such as gcode_move
        self.move(list(coord) + self.commanded_pos[len(coord) :], speed)
        for handler in self.manual_move_handlers:
            handler()


class _FakeGCodeMove:
    # Like the real gcode_move, tracks its own copy of the position
    def __init__(self, toolhead):
        self.toolhead = toolhead
        toolhead.manual_move_handlers.append(self.reset_last_position)
        self.reset_last_position()

    def reset_last_position(self):
        self.last_position = self.toolhead.get_position()


class _FakePrinter:
    def __init__(self):
        toolhead = _FakeToolhead()
        self.objects = {
            "toolhead": toolhead,
            "gcode": _FakeGCode(),
            "gcode_move": _FakeGCodeMove(toolhead),
        }

    def get_reactor(self):
        return _FakeReactor()

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)


class _FakeConfig:
    def __init__(self, printer):
        self.printer = printer

    def get_printer(self):
        return self.printer


def test_returns_to_start_position_after_test():
    printer = _FakePrinter()
    toolhead = printer.lookup_object("toolhead")
    gcode_move = printer.lookup_object("gcode_move")
    start_pos = toolhead.get_position()
    executor = resonance_tester.ResonanceTestExecutor(_FakeConfig(printer))
    # A single acceleration segment, so that the test ends in motion and
    # the toolhead stops away from where it started
    test_seq = [(0.05, 1000.0, 5.0)]

    executor.run_test(test_seq, resonance_tester.TestAxis("x"), _FakeGCmd())

    assert toolhead.visited[-2] != start_pos
    assert toolhead.get_position() == start_pos
    assert gcode_move.last_position == start_pos
