"""Check all exact SPI1 dividers and the bounded firmware I/O loop with host CC."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class LabIO(unittest.TestCase):
    def test_fifo_and_time(self):
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "test_lab_io"
            for mhz, brg, scale in [(2,0,1), (8,5,24), (12,3,24), (16,2,24), (24,1,24)]:
                with self.subTest(mhz=mhz):
                    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-O2",
                                    "-Wall", "-Wextra", "-Werror", "-Ithird_party/PeripheralCore/include",
                                    "-Itargets/dspic33ak512mps512", f"-DLAB_SPI_MHZ={mhz}",
                                    f"-DEXPECT_BRG={brg}", f"-DEXPECT_SCALE={scale}",
                                    "tests/ssc/test_lab_io.c", "-o", str(exe)],
                                   cwd=ROOT, check=True)
                    subprocess.run([str(exe)], check=True, timeout=5)

    def test_standard_buffer_dma(self):
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "test_lab_dma"
            subprocess.run([os.environ.get("CC","cc"), "-std=c11", "-O2", "-Wall", "-Wextra",
                            "-Werror", "-Ithird_party/PeripheralCore/include", "-Itargets/dspic33ak512mps512",
                            "tests/ssc/test_lab_dma.c", "-o", str(exe)],cwd=ROOT,check=True)
            subprocess.run([str(exe)], check=True, timeout=5)

    def test_timer_ownership(self):
        with tempfile.TemporaryDirectory() as temp:
            exe = Path(temp) / "test_lab_irq"
            for rate in (40, 100):
                subprocess.run([os.environ.get("CC","cc"), "-std=c11", "-O2", "-Wall", "-Wextra",
                                "-Werror", "-Itargets/dspic33ak512mps512", f"-DSHAFT_KHZ={rate}",
                                "tests/ssc/test_lab_irq.c", "-o", str(exe)],cwd=ROOT,check=True)
                subprocess.run([str(exe)], check=True, timeout=5)
