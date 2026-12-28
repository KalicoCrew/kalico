# Parsing has fast paths for what nearly every line of a print looks like.
# Each has to give what the general code gives.
import shlex
from types import SimpleNamespace

import pytest

from klippy.gcode import CommandError, GCodeDispatch


@pytest.fixture
def dispatch():
    return object.__new__(GCodeDispatch)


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
