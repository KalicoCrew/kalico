# The print path has fast paths for what nearly every line and move looks
# like. Each has to give what the general code gives.
import math
import random
import shlex
from types import SimpleNamespace

import pytest

from klippy.extras.bed_mesh import MoveSplitter, ZMesh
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


def general_calc_z(mesh, x, y):
    def locate(coord, low, dist, count):
        idx = min(count - 2, max(0, int(math.floor((coord - low) / dist))))
        return min(1.0, max(0.0, (coord - (low + dist * idx)) / dist)), idx

    def lerp(t, a, b):
        return (1.0 - t) * a + t * b

    tx, i = locate(
        x + mesh.mesh_offsets[0],
        mesh.mesh_x_min,
        mesh.mesh_x_dist,
        mesh.mesh_x_count,
    )
    ty, j = locate(
        y + mesh.mesh_offsets[1],
        mesh.mesh_y_min,
        mesh.mesh_y_dist,
        mesh.mesh_y_count,
    )
    tbl = mesh.mesh_matrix
    return lerp(
        ty,
        lerp(tx, tbl[j][i], tbl[j][i + 1]),
        lerp(tx, tbl[j + 1][i], tbl[j + 1][i + 1]),
    )


def make_mesh():
    rng = random.Random(2)
    mesh = ZMesh(
        {
            "min_x": 5.0,
            "max_x": 245.0,
            "min_y": 10.0,
            "max_y": 240.0,
            "x_count": 7,
            "y_count": 6,
            "mesh_x_pps": 2,
            "mesh_y_pps": 2,
            "algo": "bicubic",
            "tension": 0.2,
        },
        "test",
    )
    mesh.build_mesh(
        [[rng.uniform(-0.3, 0.3) for _ in range(7)] for _ in range(6)]
    )
    mesh.set_mesh_offsets([1.5, -2.0])
    return mesh


def test_mesh_height_as_before_inside_and_outside_the_mesh():
    mesh = make_mesh()
    rng = random.Random(3)
    points = [
        (rng.uniform(-30, 280), rng.uniform(-30, 280)) for _ in range(5000)
    ]
    points += [(3.5, 12.0), (243.5, 242.0), (5.0, 10.0), (245.0, 240.0)]
    for x, y in points:
        assert mesh.calc_z(x, y) == general_calc_z(mesh, x, y)


def test_short_moves_end_where_the_splitter_ends_them():
    config = SimpleNamespace(getfloat=lambda name, default, **kw: default)
    splitter = MoveSplitter(config, None)
    splitter.initialize(make_mesh(), 0.07)
    rng = random.Random(4)
    short = 0
    pos = [120.0, 120.0, 0.2, 0.0]
    for _ in range(5000):
        size = rng.choice((0.0, 0.05, 1.0, 5.0, 40.0))
        new = [
            min(250.0, max(0.0, pos[0] + rng.uniform(-size, size))),
            min(250.0, max(0.0, pos[1] + rng.uniform(-size, size))),
            0.2 + rng.choice((0.0, 0.2)),
            pos[3] + 0.1,
        ]
        factor = rng.choice((1.0, 0.4))
        splitter.build_move(pos, new, factor)
        moves = []
        while not splitter.traverse_complete:
            moves.append(list(splitter.split()))
        if splitter.is_short_move(pos, new):
            short += 1
            end = list(new)
            end[2] += splitter.calc_z_offset(new, factor)
            assert moves == [end]
        pos = new
    assert 1000 < short < 5000
