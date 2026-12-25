"""Excluding an object must not change how the other objects are printed."""

import collections
import math

import pytest

from klippy.extras import exclude_object, firmware_retraction, gcode_move

TRAVEL_SPEED = 300.0
OBJECTS = {"FIRST": (100.0, 100.0), "LAST": (150.0, 150.0)}
LAYERS = [0.3, 0.5, 0.7, 0.9]
CONFIG = {
    "retract_length": 2.0,
    "retract_speed": 40.0,
    "unretract_speed": 40.0,
    "max_velocity": TRAVEL_SPEED,
    "max_z_velocity": 15.0,
}
RETRACTION = {
    "firmware": ("G10", "G11"),
    "slicer": ("G1 E-2 F2400", "G1 E2 F2400"),
}

Line = collections.namedtuple("Line", "text owner layer")
Move = collections.namedtuple("Move", "line start end speed")


class CommandError(Exception):
    pass


class GCodeCommand:
    error = CommandError

    def __init__(self, commandline, params):
        self.commandline = commandline
        self.params = params

    def get_commandline(self):
        return self.commandline

    def get_command_parameters(self):
        return self.params

    def get(self, name, default=CommandError, **kwargs):
        if name in self.params:
            return self.params[name]
        if default is CommandError:
            raise CommandError(f"Missing {name}")
        return default

    def get_float(self, name, default=CommandError, **kwargs):
        value = self.get(name, default)
        return value if value is None else float(value)

    def respond_info(self, msg, log=True):
        pass


class GCode:
    error = CommandError
    Coord = collections.namedtuple("Coord", "x y z e")

    def __init__(self):
        self.handlers = {}

    def register_command(self, cmd, func, *args, **kwargs):
        self.handlers[cmd] = func

    def respond_info(self, msg, log=True):
        pass

    def run(self, commandline):
        command, *words = commandline.split()
        if command[1:].isdigit():
            params = {word[0]: word[1:] for word in words}
        else:
            params = dict(word.split("=", 1) for word in words)
        self.handlers[command](GCodeCommand(commandline, params))


class Toolhead:
    def __init__(self):
        self.position = [0.0, 0.0, 0.0, 0.0]
        self.moves = []
        self.line = None

    def get_position(self):
        return list(self.position)

    def move(self, newpos, speed):
        start = tuple(self.position)
        self.moves.append(Move(self.line, start, tuple(newpos), speed))
        self.position = list(newpos)

    def get_extruder(self):
        return self

    def get_name(self):
        return "extruder"

    def get_kinematics(self):
        return self

    def get_status(self, eventtime):
        return {"axis_maximum": [200.0, 200.0, 200.0]}


class TuningTower:
    def is_active(self):
        return False


class Printer:
    config_error = CommandError

    def __init__(self):
        self.objects = {}
        self.event_handlers = collections.defaultdict(list)

    def lookup_object(self, name, default=CommandError):
        if name in self.objects:
            return self.objects[name]
        if default is CommandError:
            raise CommandError(f"Unknown object {name}")
        return default

    def load_object(self, config, name):
        return self.objects[name]

    def register_event_handler(self, event, callback):
        self.event_handlers[event].append(callback)

    def send_event(self, event):
        for callback in self.event_handlers[event]:
            callback()


class Config:
    def __init__(self, printer):
        self.printer = printer

    def get_printer(self):
        return self.printer

    def getsection(self, name):
        return self

    def getfloat(self, name, default=None, **kwargs):
        return CONFIG.get(name, default)

    def getboolean(self, name, default=None, **kwargs):
        return default


def perimeter(x, y):
    corners = [(10, 0), (10, 5), (10, 10), (5, 10), (0, 10), (0, 5)]
    return ["G1 F1800"] + [f"G1 X{x + dx} Y{y + dy} E.2" for dx, dy in corners]


def sliced_print(retraction):
    """Two objects per layer, with the moves between them placed as
    PrusaSlicer places them: the travel to the next object in the same
    layer follows EXCLUDE_OBJECT_START of that object, while the travel
    to the first object of the next layer precedes EXCLUDE_OBJECT_END of
    the last object of the current layer."""
    retract, unretract = RETRACTION[retraction]
    (first_x, first_y), (last_x, last_y) = OBJECTS["FIRST"], OBJECTS["LAST"]
    start = ["G90", "M83", f"G1 X{first_x} Y{first_y} Z{LAYERS[0]} F18000"]
    lines = [Line(text, None, 0) for text in start]
    for layer, z in enumerate(LAYERS):
        first = [
            "EXCLUDE_OBJECT_START NAME=FIRST",
            f"G1 Z{z} F720",
            unretract,
            *perimeter(first_x, first_y),
            retract,
            f"G1 X{first_x + 0.5} Y{first_y + 5.5} Z{z + 0.1:.1f} F5170",
            "EXCLUDE_OBJECT_END NAME=FIRST",
        ]
        last = [
            "EXCLUDE_OBJECT_START NAME=LAST",
            f"G1 X{last_x} Y{last_y} F18000",
            f"G1 Z{z} F720",
            unretract,
            *perimeter(last_x, last_y),
            retract,
        ]
        if layer + 1 < len(LAYERS):
            next_z = LAYERS[layer + 1]
            last += [
                f"G1 X{last_x - 0.5} Y{last_y + 4.5} Z{next_z} F2660",
                f"G1 X{first_x} Y{first_y} F18000",
            ]
        last.append("EXCLUDE_OBJECT_END NAME=LAST")
        lines += [Line(text, "FIRST", layer) for text in first]
        lines += [Line(text, "LAST", layer) for text in last]
    return lines


def run_print(lines, excluded=None):
    printer = Printer()
    gcode = GCode()
    toolhead = Toolhead()
    printer.objects.update(
        gcode=gcode, toolhead=toolhead, tuning_tower=TuningTower()
    )
    config = Config(printer)
    for module in (gcode_move, exclude_object, firmware_retraction):
        name = module.__name__.rsplit(".", 1)[-1]
        printer.objects[name] = module.load_config(config)
    printer.send_event("klippy:ready")
    printer.send_event("klippy:connect")
    if excluded is not None:
        gcode.run("EXCLUDE_OBJECT NAME=" + excluded)
    for number, line in enumerate(lines):
        toolhead.line = number
        gcode.run(line.text)
    return toolhead.moves


def extruded(move):
    return round(move.end[3] - move.start[3], 6)


def extruder_moves(moves, lines, owner):
    """Every move of the extruder made for an object after the first
    layer, with the toolhead positions it started and ended at."""
    result = []
    for move in moves:
        line = lines[move.line]
        if line.owner != owner or not line.layer or not extruded(move):
            continue
        numbers = move.start[:3] + move.end[:3] + (extruded(move), move.speed)
        result.append((line.text,) + tuple(round(n, 6) for n in numbers))
    return result


@pytest.mark.parametrize("retraction", RETRACTION)
@pytest.mark.parametrize(
    "excluded, printed", [("FIRST", "LAST"), ("LAST", "FIRST")]
)
def test_remaining_object_is_printed_unchanged(retraction, excluded, printed):
    lines = sliced_print(retraction)
    reference = run_print(lines)
    moves = run_print(lines, excluded)

    assert extruder_moves(moves, lines, excluded) == []
    assert extruder_moves(moves, lines, printed) == extruder_moves(
        reference, lines, printed
    )
    for move in moves:
        distance = math.dist(move.start[:2], move.end[:2])
        if distance > 5.0 and not extruded(move):
            assert move.speed == TRAVEL_SPEED, lines[move.line].text
