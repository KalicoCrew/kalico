import math
import random
from types import SimpleNamespace

from klippy.extras.bed_mesh import MoveSplitter, ZMesh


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
