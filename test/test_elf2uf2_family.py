"""The Pico boot ROM ignores UF2 blocks for the wrong chip family."""

import struct
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_rp2350_uf2_family(tmp_path):
    tool = tmp_path / "elf2uf2"
    subprocess.run(
        [
            "c++",
            "-std=c++11",
            "-I",
            str(ROOT / "lib/pico-sdk"),
            str(ROOT / "lib/elf2uf2/main.cpp"),
            "-o",
            str(tool),
        ],
        check=True,
    )
    ident = b"\x7fELF\x01\x01\x01" + bytes(9)
    header = ident + struct.pack(
        "<HHIIIIIHHHHHH", 2, 40, 1, 0x10000001, 52, 0, 0, 52, 32, 1, 0, 0, 0
    )
    program = struct.pack("<8I", 1, 84, 0x10000000, 0x10000000, 4, 4, 5, 4)
    elf = tmp_path / "firmware.elf"
    elf.write_bytes(header + program + b"test")
    for chip, family in (("rp2040", 0xE48BFF56), ("rp2350", 0xE48BFF59)):
        output = tmp_path / (chip + ".uf2")
        subprocess.run([str(tool), str(elf), str(output), chip], check=True)
        data = output.read_bytes()
        assert len(data) == 512
        assert struct.unpack_from("<I", data, 28)[0] == family
    default = tmp_path / "default.uf2"
    subprocess.run([str(tool), str(elf), str(default)], check=True)
    assert default.read_bytes() == (tmp_path / "rp2040.uf2").read_bytes()
