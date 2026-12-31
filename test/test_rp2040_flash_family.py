import shutil
import struct
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def loader(tmp_path_factory):
    if not shutil.which("pkg-config") or subprocess.call(
        ["pkg-config", "--exists", "libusb-1.0"]
    ):
        pytest.skip("libusb development files are unavailable")
    path = tmp_path_factory.mktemp("flash_loader")
    source = path / "loader.c"
    source.write_text("""
#define main flash_tool_main
#include "main.c"
#undef main
int main(int argc, char **argv) {
    struct flash_data *image = calloc(1, sizeof(*image));
    int rc = load_flash_data(argv[1], image, atoi(argv[2]));
    printf("%zu %d %d\\n", image->num_blocks, image->write_blocks[0],
           image->write_blocks[1]);
    free(image);
    return rc != 0;
}
""")
    flags = subprocess.check_output(
        ["pkg-config", "--cflags", "--libs", "libusb-1.0"], text=True
    ).split()
    binary = path / "loader"
    subprocess.run(
        [
            "cc",
            "-DHAS_LIBUSB",
            "-I",
            str(ROOT / "lib/rp2040_flash"),
            "-I",
            str(ROOT / "lib/pico-sdk"),
            str(source),
            str(ROOT / "lib/rp2040_flash/picoboot_connection.c"),
            *flags,
            "-o",
            str(binary),
        ],
        check=True,
    )
    return binary


def block(family, address):
    header = struct.pack(
        "<8I", 0x0A324655, 0x9E5D5157, 0x2000, address, 256, 0, 1, family
    )
    return header + bytes(476) + struct.pack("<I", 0x0AB16F30)


@pytest.mark.parametrize("model, expected", [(0, "1 1 0"), (1, "1 0 1")])
def test_selects_connected_chip_family(loader, tmp_path, model, expected):
    image = tmp_path / "mixed.uf2"
    image.write_bytes(
        block(0xE48BFF56, 0x10000000) + block(0xE48BFF59, 0x10000100)
    )
    result = subprocess.run(
        [str(loader), str(image), str(model)], text=True, capture_output=True
    )
    assert result.returncode == 0
    assert result.stdout.strip() == expected


def test_no_usable_page_is_an_error(loader, tmp_path):
    image = tmp_path / "wrong.uf2"
    image.write_bytes(block(0xE48BFF56, 0x10000000))
    result = subprocess.run(
        [str(loader), str(image), "1"], text=True, capture_output=True
    )
    assert result.returncode != 0
