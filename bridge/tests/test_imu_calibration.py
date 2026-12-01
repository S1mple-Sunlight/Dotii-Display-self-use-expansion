"""Run the firmware calibration math and persistence paths on the host."""
import os
from pathlib import Path
import shutil
import subprocess
import unittest

from dotii_test_support import temporary_directory

TESTS = Path(__file__).resolve().parent
MAIN = TESTS.parents[1] / "main"
FIXTURE = TESTS / "imu_calibration_fixture"
COMPILER = shutil.which("gcc") or shutil.which("cc") or shutil.which("clang")


class ImuCalibrationTests(unittest.TestCase):
    def test_flash_bundle_contains_calibration_ui_and_storage(self):
        # The flasher reads the shipped bundle even when .codex/build is newer.
        image = (MAIN.parent / "firmware" / "state_display.bin").read_bytes()
        for marker in ("六面校准", "仅校准陀螺仪", "保存校准", "profile_v1"):
            with self.subTest(marker=marker):
                self.assertGreaterEqual(image.find(marker.encode("utf-8") + b"\0"), 0)

    @unittest.skipUnless(COMPILER, "host C compiler required")
    def test_calibration_and_recovery(self):
        with temporary_directory() as scratch:
            binary = Path(scratch) / ("calibration.exe" if os.name == "nt" else "calibration")
            subprocess.run([
                COMPILER, "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-I", str(FIXTURE), "-I", str(MAIN), str(FIXTURE / "test.c"),
                str(MAIN / "imu_calibration.c"), "-lm", "-o", str(binary),
            ], check=True)
            subprocess.run([str(binary)], check=True)
