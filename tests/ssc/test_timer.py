"""Offline timer regression without an external stack or target toolchain."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"tools"))
from shaft_motor import build_wave, identify
from shaft_irq import image_set
from ssc_lab_profile import HAL
from twincat_lab import hex_window


class Timer(unittest.TestCase):
    def test_all_virtual_angles(self):
        with tempfile.TemporaryDirectory() as td:
            exe = Path(td)/"timer"
            build_wave(HAL,Path(td))
            subprocess.run([os.environ.get("CC","cc"),"-std=c11","-O2","-Wall","-Wextra","-Werror",
                            "-I"+str(HAL/"include"),"-Icompat/ssc","-I"+td,"tests/ssc/test_timer_foc.c",
                            str(HAL/"src/core/foc_core.c"),"-o",str(exe)],cwd=ROOT,check=True)
            subprocess.run([str(exe)],check=True,timeout=10)

    def test_timer_vector_window(self):
        data = b":0200000400807A\n:0200F0001234C8\n:0200F20056783E\n:00000001FF\n"
        self.assertEqual(hex_window(data,0x8000f0,4),bytes.fromhex("12345678"))
        first = b":0200F0001234C8\n"
        for image in (data.replace(b"3E",b"3F"), data.replace(first,first*2),
                      data.replace(b":0200F20056783E\n",b"")):
            with self.assertRaises(ValueError):
                hex_window(image,0x8000f0,4)

    def test_image_set_binds_order_and_content(self):
        rows={k:{"O1":{"hex":"0"*64},"O3":{"hex":"1"*64}}
              for k in ("40free","40dc","100free","100dc")}
        expected=image_set(rows)
        row=rows["100dc"]
        row["O1"],row["O3"]=row["O3"],row["O1"]
        self.assertNotEqual(image_set(rows),expected)
        del row["O3"]
        with self.assertRaises(KeyError):
            image_set(rows)

    def test_synthetic_rl_fit(self):
        m={"R":0.2,"Ld":0.0003,"Lq":0.0004}
        fit=identify(m)
        self.assertLess(fit["max_relative_error"],0.02)
        self.assertTrue(all(0<g<=32767 for g in fit["gains"]))

    def test_experiment_needs_explicit_inputs(self):
        for tool in ("build_ssc_host.py","build_ak_ssc.py"):
            result=subprocess.run([sys.executable,"tools/"+tool,"--virtual-axes","--timer-irq",
                                   "--ssc-root","."],cwd=ROOT,text=True,capture_output=True)
            self.assertEqual(result.returncode,2)
            self.assertIn("timer profile requires",result.stderr)
