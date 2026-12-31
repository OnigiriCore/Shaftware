"""Exact-device link of the compute probe and compile-only check of the PDI."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from shaft_identify import demo, prepare, FIELDS
from ssc_lab_profile import HAL, ROOT, require_hal


def main():
    require_hal()
    sys.path.insert(0, str(HAL / "tools"))
    from mcu import resolve_dsc_toolchain
    cpu = "33AK512MPS512"
    compiler, pack, _, linker = resolve_dsc_toolchain("DSPIC33AK_MP_DFP_ROOT", f"p{cpu}.gld")
    pdsc = ET.parse(pack.parent/"Microchip.dsPIC33AK-MP_DFP.pdsc")
    if pdsc.find("./releases/release").get("version") != "1.6.273":
        raise SystemExit("Expected MP DFP 1.6.273")
    if "v4.00.00" not in subprocess.check_output([compiler, "--version"], text=True):
        raise SystemExit("Expected XC-DSC 4.00")
    nm = compiler.with_name("xc-dsc-nm"+compiler.suffix)
    target = ROOT/"targets/dspic33ak512mps512"
    with tempfile.TemporaryDirectory() as td:
        out = Path(td)
        samples = out/"samples.csv"
        with samples.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(FIELDS)
            writer.writerows(demo())
        prepare(samples, out)
        for opt in ("-O1", "-O3"):
            flags = [compiler, f"-mcpu={cpu}", f"-mdfp={pack}", opt, "-std=c11",
                     "-fno-strict-aliasing", "-Wall", "-Wextra", "-Werror",
                     "-I"+str(HAL/"include"), "-I"+str(ROOT/"compat/ssc"), "-I"+td]
            elf = out/f"compute{opt}.elf"
            subprocess.run([*flags, ROOT/"tests/ssc/rl40_compute.c", HAL/"src/core/foc_core.c",
                            "-T", linker, "-Wl,--stack=4096,--heap=0", "-o", elf], cwd=out, check=True)
            symbols = subprocess.check_output([nm, f"-mdfp={pack}", elf], text=True)
            names = {line.split()[-1].lstrip("_") for line in symbols.splitlines() if line.strip()}
            if not {"shaft_tick", "mcu_hal_foc_step", "shaft_probe_position"} <= names:
                raise SystemExit("Missing compute probe symbols")
            print(cpu, opt, "RL40 compute and FOC linked", flush=True)
            # Compile actual device code separately. Never provide dummy SSC functions.
            for source in (target/"ssc_lab_main.c", target/"ssc_lab_config.c",
                           ROOT/"experiments/shaft/direct.c", HAL/"src/core/time.c"):
                obj = out/f"{source.stem}{opt}.o"
                subprocess.run([*flags, "-I"+str(ROOT/"include"), "-I"+str(target),
                                "-DMCU_HAL_VIRTUAL_AXES", "-DMCU_HAL_LAN9253_BURST",
                                "-DMCU_HAL_SSC_COMM_BRINGUP", "-DMCU_HAL_LAB_SYNC0",
                                "-DSHAFT_RL40", "-DSHAFT_IRQ", "-DSHAFT_KHZ=40",
                                "-DSHAFT_TUNED_CSP", "-DSHAFT_MULTIRATE", "-DSHAFT_DMA",
                                "-DSHAFT_DIRECT", "-DLAB_SPI_MHZ=24", "-DVENDOR_ID=0xffffffffu",
                                "-DPRODUCT_CODE=0xfffffffeu", "-DREVISION_NUMBER=0xfffffffdu",
                                "-DSERIAL_NUMBER=0x10203040u", "-include", ROOT/"compat/ssc/ssc_config.h",
                                "-c", source, "-o", obj], cwd=out, check=True)
                if not obj.stat().st_size:
                    raise SystemExit("Empty object")
            print(cpu, opt, "PDI, SPI/DMA, timer and configuration compiled only")
    print("No SSC link, target execution, timing or hardware test")


if __name__ == "__main__":
    main()
