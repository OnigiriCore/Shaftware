"""Offline end-to-end fit, header, virtual IRQ and paired command tests."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"tools"))
from shaft_identify import demo, identify


class Native40(unittest.TestCase):
    def test_demo_to_paired_motion(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td)
            cli = [sys.executable, "tools/shaft_identify.py", str(path/"input.csv"), "--out", td]
            subprocess.run(cli + ["--demo"], cwd=ROOT, check=True, capture_output=True)
            replay = subprocess.check_output(cli, cwd=ROOT)
            motors = json.loads((path/"motors.json").read_text())
            self.assertEqual(motors, json.loads(replay))
            for motor, truth in zip(motors, [(0.32, 0.00024, 0.00031), (0.47, 0.00038, 0.00044)]):
                for field, value in zip(("R", "Ld", "Lq"), truth):
                    self.assertLess(abs(motor[field]/value-1), 0.002)
                self.assertLess(motor["peak_error_a"], 0.001)
            self.assertEqual([m["ki"] for m in motors], [482, 708])
            exe = path/"paired"
            flags = ["-DSHAFT_IRQ", "-DSHAFT_MULTIRATE", "-DSHAFT_TUNED_CSP",
                     "-DSHAFT_RL40", "-DSHAFT_TEST_OBJECTS", "-DSHAFT_KHZ=40",
                     "-DMCU_HAL_LAB_SYNC0", "-Itests/ssc", "-Icompat/ssc",
                     "-Ithird_party/PeripheralCore/include", "-I"+td]
            subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-O2", "-Wall", "-Wextra",
                            "-Werror", *flags, "tests/ssc/test_rl40.c",
                            "third_party/PeripheralCore/src/core/foc_core.c", "-o", str(exe)],
                           check=True, cwd=ROOT)
            subprocess.run([str(exe)], check=True, timeout=10)

    def test_reject_bad_capture(self):
        rows = list(demo())
        for index, field, value in [(8, 2, 225), (40, 3, "nan"), (60, 4, 10),
                                    (488, 4, -4), (510, 0, "2")]:
            bad = list(rows)
            item = list(bad[index])
            item[field] = value
            bad[index] = item
            with self.subTest(index=index), self.assertRaises(ValueError):
                identify(bad)
        for bad in [rows[:-500], [(*row[:3], 0, row[4]) for row in rows],
                    [(*row[:4], -row[4]) for row in rows],
                    [(*row[:4], row[4]*1.2 if row[1] == "d" else row[4]) for row in rows]]:
            with self.assertRaises(ValueError):
                identify(bad)

    def test_profile_isolation(self):
        cmd = [sys.executable, "tools/build_ak_ssc.py", "--rl40", "input.csv",
               "--ssc-root", ".", "--spi-mhz", "24", "--timer-irq"]
        for extra in [["--rate-khz", "100"], ["--rate-khz", "40", "--ak-pi", "."]]:
            result = subprocess.run(cmd+extra, cwd=ROOT, capture_output=True)
            self.assertIn(b"--rl40 requires", result.stderr)
            self.assertEqual(result.returncode, 2)
