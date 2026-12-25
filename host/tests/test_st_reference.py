"""Эталон для дальномеров записан настоящим драйвером ST: проверяем, что он не устарел.

Стенд ``tools/st_reference`` собирает драйвер ST целиком и гоняет его с моделью датчика из эмулятора.
Саму прошивку с этим эталоном сверяет ``test_firmware_tof_emulated.py``.
"""

import shutil
import subprocess
from pathlib import Path

import pytest

STAND = Path(__file__).resolve().parents[2] / "tools" / "st_reference"


def test_reference_matches_the_driver_from_st():
    for program in ("node", "gcc"):
        if shutil.which(program) is None:
            pytest.skip(f"нет {program}")
    checked = subprocess.run(
        ["node", "record.mjs", "--check"],
        cwd=STAND,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        encoding="utf-8",
        timeout=300,
    )
    assert checked.returncode == 0, checked.stdout + checked.stderr
