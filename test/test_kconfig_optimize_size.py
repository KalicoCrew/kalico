import os
import pathlib
import subprocess
import sys

import pytest

ROOT = pathlib.Path(__file__).parent.parent
sys.path.insert(0, str(ROOT / "lib" / "kconfiglib"))

import kconfiglib  # noqa: E402

KCONFIG = str(ROOT / "src" / "Kconfig")


@pytest.fixture(scope="module", autouse=True)
def _repo_root_cwd():
    # As in test_kconfig_defconfig_roundtrip.py: src/Kconfig sources the
    # generated src/extras/Kconfig, relative to cwd.
    previous = os.getcwd()
    os.chdir(ROOT)
    subprocess.run(
        ["bash", str(ROOT / "scripts" / "find-firmware-extras.sh")],
        cwd=ROOT,
        check=True,
    )
    try:
        yield
    finally:
        os.chdir(previous)


@pytest.mark.parametrize(
    "mach, limited",
    [("MACH_STM32F042", True), ("MACH_STM32F103", False)],
)
def test_optimize_size_defaults_on_for_limited_code_size(
    mach, limited, tmp_path
):
    config = tmp_path / ".config"
    config.write_text(f"CONFIG_MACH_STM32=y\nCONFIG_{mach}=y\n")
    kconf = kconfiglib.Kconfig(KCONFIG, suppress_traceback=True)
    kconf.load_config(str(config), replace=True)

    assert kconf.syms[mach].str_value == "y"
    assert kconf.syms["HAVE_LIMITED_CODE_SIZE"].str_value == (
        "y" if limited else "n"
    )
    assert kconf.syms["WANT_OPTIMIZE_SIZE"].str_value == (
        "y" if limited else "n"
    )
