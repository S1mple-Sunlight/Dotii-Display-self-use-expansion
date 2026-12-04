"""Exercise the firmware's calibration and attitude code on the host."""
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


def run_imu_fixture(test_source, module):
    with temporary_directory() as scratch:
        binary = Path(scratch) / (module + (".exe" if os.name == "nt" else ""))
        subprocess.run([
            COMPILER, "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-I", str(FIXTURE), "-I", str(MAIN), str(test_source),
            str(MAIN / (module + ".c")), "-lm", "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)


class ImuCalibrationTests(unittest.TestCase):
    def test_flash_bundle_contains_calibration_ui_and_storage(self):
        # The flasher reads the shipped bundle even when .codex/build is newer.
        image = (MAIN.parent / "firmware" / "state_display.bin").read_bytes()
        for marker in ("六面校准", "仅校准陀螺仪", "保存校准", "profile_v1"):
            with self.subTest(marker=marker):
                self.assertGreaterEqual(image.find(marker.encode("utf-8") + b"\0"), 0)

    @unittest.skipUnless(COMPILER, "host C compiler required")
    def test_calibration_and_recovery(self):
        run_imu_fixture(FIXTURE / "test.c", "imu_calibration")

    def test_flash_bundle_contains_attitude_page(self):
        image = (MAIN.parent / "firmware" / "state_display.bin").read_bytes()
        for caption in ("姿态角", "姿态仪", "地平线", "俯仰角", "横滚角", "相对偏航角", "偏航归零", "横滚与偏航无定义"):
            with self.subTest(caption=caption):
                self.assertGreaterEqual(image.find(caption.encode("utf-8") + b"\0"), 0)

    @unittest.skipUnless(COMPILER, "host C compiler required")
    def test_pitch_roll_mount_tracking_and_recovery(self):
        run_imu_fixture(TESTS / "imu_attitude_fixture" / "test.c", "imu_attitude")

    @unittest.skipUnless(COMPILER, "host C compiler required")
    def test_horizon_projection(self):
        run_imu_fixture(TESTS / "imu_attitude_fixture" / "horizon.c", "attitude_horizon")
