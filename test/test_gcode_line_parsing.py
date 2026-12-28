# Parsing has fast paths for what nearly every line of a print looks like.
# Each has to give what the general code gives.
import random
import shlex
from types import SimpleNamespace

import pytest

from klippy.gcode import CommandError, GCodeDispatch


def general_parse(line):
    parts = GCodeDispatch.args_r.split(line.upper())
    if "".join(parts[:2]) == "N":
        cmd = "".join(parts[3:5]).strip()
    else:
        cmd = "".join(parts[:3]).strip()
    return cmd, {
        parts[i]: parts[i + 1].strip() for i in range(1, len(parts), 2)
    }


@pytest.fixture
def dispatch():
    return object.__new__(GCodeDispatch)


@pytest.mark.parametrize(
    "line",
    [
        "G1 X10.5 Y-3 E.8 F3000",
        "g1 x1 y2",
        "G28",
        "T0",
        "M104 S200 T1",
        "G1 X1 X2",
        "G1  X1",
        "G1 X1 ",
        "G1 X 1",
        "G1X1Y2",
        "G1 X",
        "G1 X1E5",
        "N12 G1 X1",
        "N5",
        "M117 A1",
        "M117 Hello 5",
        "G1.5 X1",
        "G92 E0",
        "M205 X+1",
        "G1 X1 *33",
        "G1\tX1",
        "",
        "5",
        "G1 X1.2.3",
        "G1 X--1",
    ],
)
def test_plain_lines_parse_as_before(dispatch, line):
    assert dispatch._parse_line(line) == general_parse(line)


def test_random_lines_parse_as_before(dispatch):
    rng = random.Random(1)
    for _ in range(20000):
        line = "".join(
            rng.choice("GGMNTXYZEF  0123456789.-+*")
            for _ in range(rng.randrange(18))
        ).strip()
        assert dispatch._parse_line(line) == general_parse(line), line


def extended(dispatch, raw):
    gcmd = SimpleNamespace(
        _params={},
        get_raw_command_parameters=lambda: raw,
        get_commandline=lambda: raw,
    )
    return dispatch._get_extended_params(gcmd)._params


def general_extended(raw):
    lexer = shlex.shlex(raw, posix=True)
    lexer.whitespace_split = True
    lexer.commenters = "#;"
    return {k.upper(): v for k, v in (arg.split("=", 1) for arg in lexer)}


@pytest.mark.parametrize(
    "raw",
    [
        "",
        "ACCEL=600 ACCEL_TO_DECEL=300",
        "name=Part_1.stl_id_0_copy_0",
        "A=1  B=2\tC=3",
        "A=",
        "A=B=C",
        "A={x|int} B=[1,2]",
        "A=1 a=2",
        'MSG="two words" B=1',
        "MSG='x' B=1",
        "A=1 # note",
        "A=1 ;note",
        "A=a\\ b",
        "NAME=caf\u00e9 B=2",
        "A=1\u00a0B=2",
    ],
)
def test_extended_params_as_before(dispatch, raw):
    assert extended(dispatch, raw) == general_extended(raw)


@pytest.mark.parametrize("raw", ["A", "A=1 B", '"A', "A=1 'x"])
def test_malformed_extended_params_still_refused(dispatch, raw):
    with pytest.raises(CommandError):
        extended(dispatch, raw)
