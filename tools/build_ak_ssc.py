#!/usr/bin/env python3
"""Compile/link externally supplied SSC for explicit dsPIC33AK profiles.

SSC and its generated binaries stay in external/build directories. No compiler
download, GitHub Actions, flashing, or hardware operation is performed here.
"""
import argparse
import hashlib
import json
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from ssc_lab_profile import HAL, ROOT, require_hal, lab_flags, lab_folder, SPI_MHZ
import sys
from build_ssc_host import SSC_FILES, resolve_ssc


def integer(value):
    number = int(value, 0)
    if not 0 <= number <= 0xffffffff:
        raise argparse.ArgumentTypeError("identity must fit uint32")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ssc-root", required=True, type=Path)
    parser.add_argument("--vendor-id", type=integer, default=0)
    parser.add_argument("--product-code", type=integer, default=0)
    parser.add_argument("--revision", type=integer, default=0)
    parser.add_argument("--serial", type=integer, default=0)
    parser.add_argument("--communication-bringup", action="store_true",
                        help="compile an active communication entry point; no motor outputs")
    parser.add_argument("--virtual-axes", action="store_true")
    parser.add_argument("--device", choices=("33AK512MPS512",),
                        default="33AK512MPS512")
    parser.add_argument("--sync0", action="store_true", help="polled AL event lab variant")
    parser.add_argument("--spi-mhz", type=int, choices=SPI_MHZ, default=2)
    args = parser.parse_args()
    require_hal()
    if not args.virtual_axes or not args.communication_bringup:
        parser.error("use twincat_lab.py or pass --virtual-axes --communication-bringup")
    sys.path.insert(0, str(HAL / "tools"))
    from mcu import resolve_dsc_toolchain
    pack_name, release, dfp_var = "dsPIC33AK-MP_DFP", "1.6.273", "DSPIC33AK_MP_DFP_ROOT"
    identity = dict(vendor_id=args.vendor_id, product_code=args.product_code,
                    revision=args.revision, serial=args.serial)
    if args.communication_bringup and not all(
            identity[k] for k in ("vendor_id", "product_code", "revision")):
        parser.error("bring-up requires nonzero authorized vendor/product/revision")
    src = resolve_ssc(args.ssc_root)
    compiler, pack, bin2hex, linker = resolve_dsc_toolchain(
        dfp_var, f"p{args.device}.gld")
    version = subprocess.check_output([str(compiler), "--version"], text=True)
    if "v4.00.00" not in version:
        parser.error("this profile is validated with XC-DSC 4.00 only")
    pdsc = next(pack.parent.glob(f"Microchip.{pack_name}.pdsc"), None)
    first_release = ET.parse(pdsc).find("./releases/release") if pdsc else None
    if first_release is None or first_release.get("version") != release:
        parser.error(f"this profile requires {pack_name} {release}")
    device_header = next(pack.rglob(f"p{args.device}.h"), None)
    if device_header is None:
        parser.error("exact device header missing")
    out = ROOT / "build" / lab_folder(args.device, args.sync0, args.spi_mhz)
    out.mkdir(parents=True, exist_ok=True)
    stem = "lab"
    elf, map_file, evidence = (out / (stem + ".elf"), out / (stem + ".map"),
                               out / "build-evidence.json")
    hexfile = elf.with_suffix(".hex")
    for file in (elf, map_file, evidence, hexfile):
        file.unlink(missing_ok=True)
    target = ROOT / "targets" / ("dspic" + args.device.lower())
    common = [str(compiler), f"-mcpu={args.device}", f"-mdfp={pack}",
              "-std=c11", "-O1", "-fno-strict-aliasing", "-Wall", "-Wextra",
              "-I" + str(ROOT / "include"), "-I" + str(HAL / "include"), "-I" + str(ROOT / "compat/ssc"),
              "-I" + str(src), "-I" + str(target),
              "-include", str(ROOT / "compat/ssc/ssc_config.h")]
    for macro, value in zip(("VENDOR_ID", "PRODUCT_CODE", "REVISION_NUMBER", "SERIAL_NUMBER"),
                            identity.values()):
        common.append(f"-D{macro}={value}u")
    if args.communication_bringup:
        common.append("-DMCU_HAL_SSC_COMM_BRINGUP=1")
    sources = [src / name for name in SSC_FILES] + [
        ROOT / "compat/ssc/ssc_port.c", HAL / "src/core/time.c",
        HAL / "src/core/lan9253_esc.c", HAL / "src/core/foc_core.c"]
    common.append(f"-DLAB_SPI_MHZ={args.spi_mhz}")
    sources += [ROOT / "compat/ssc/virtual_axes.c", target / "ssc_lab_config.c",
                target / "ssc_lab_main.c"]
    if args.sync0:
        common.append("-DMCU_HAL_LAB_SYNC0=1")
    commands, objects = [], []
    with (out / "compile-link.log").open("w") as log:
        log.write(version)
        def run(command):
            commands.append(command)
            log.write("COMMAND " + json.dumps(command) + "\n")
            log.flush()
            subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
        for index, source in enumerate(sources):
            obj = out / f"{index:02d}_{source.stem}.o"
            command = common + (["-Werror"] if source.is_relative_to(ROOT) else [])
            if args.virtual_axes:
                command += lab_flags(source)
            run(command + ["-MMD", "-MF", str(obj.with_suffix(".d")),
                           "-c", str(source), "-o", str(obj)])
            objects.append(obj)
        run([str(compiler), f"-mcpu={args.device}", f"-mdfp={pack}",
             "-T", str(linker), "-Wl,-Map=" + str(map_file),
             "-Wl,--stack=4096,--heap=0,--report-mem",
             *map(str, objects), "-o", str(elf)])
        if args.virtual_axes:
            run([str(bin2hex), str(elf)])
    if not elf.is_file() or not map_file.is_file():
        raise SystemExit("linker produced no ELF/map")
    nm = compiler.parent / ("xc-dsc-nm.exe" if compiler.suffix == ".exe" else "xc-dsc-nm")
    undefined = subprocess.check_output([str(nm), f"-mdfp={pack}", "-u", str(elf)], text=True).strip()
    (out / "undefined-symbols.txt").write_text(undefined + "\n")
    # These four optional weak hooks belong to the XC-DSC startup runtime.
    # Strong unresolved symbols, or a new unexpected weak hook, still fail.
    allowed_weak = {"__RAMFUNC_END", "__RAMFUNC_START", "__has_user_init", "__user_init"}
    optional_weak = []
    for line in undefined.splitlines():
        fields = line.split()
        if len(fields) != 2 or fields[0] not in ("w", "v") or fields[1] not in allowed_weak:
            raise SystemExit("unexpected undefined symbol; inspect undefined-symbols.txt")
        optional_weak.append(fields[1])
    def entry(path):
        return {"path": str(path), "bytes": path.stat().st_size,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
    external_files = [entry(p) for p in sorted(src.glob("*")) if p.suffix in (".h", ".c")]
    local_headers = [ROOT / "compat/ssc/ssc_config.h", ROOT / "compat/ssc/ssc_hw.h",
                     ROOT / "include/mcu_hal/ssc_port.h"]
    artifacts = [elf, map_file]
    if args.virtual_axes:
        symbols = subprocess.check_output([str(nm), f"-mdfp={pack}", str(elf)], text=True)
        for required in ("mcu_hal_foc_step", "mcu_hal_ssc_service", "lab_axes_init",
                         "APPL_OutputMapping", "APPL_InputMapping", "mcu_hal_lan9253_pdi_open"):
            if not any(line.split()[-1].lstrip("_") == required for line in symbols.splitlines() if line.strip()):
                raise SystemExit("missing lab symbol: " + required)
        if any(s in symbols for s in ("mcu_hal_foc_hw_", "ak_foc_platform_", "mcu_hal_adc_open")):
            raise SystemExit("unexpected physical control backend in lab link")
        local_headers += [target / "ssc_lab_pins.h", target / "ssc_lab_io.h"]
        artifacts.append(hexfile)
    result = {"scope": "exact_device_compile_link_only", "device": args.device,
              "virtual_axes": args.virtual_axes, "sync0": args.sync0, "dfp_version": release,
              "compiler": version, "compiler_binary": entry(compiler),
              "pack": entry(pdsc), "device_header": entry(device_header),
              "linker": entry(linker),
              "identity": identity, "entry_point": "communication_bringup", "commands": commands,
              "sources": [entry(p) for p in sources + local_headers],
              "external_ssc_inputs": external_files,
              "compiler_dependency_records": [entry(p) for p in sorted(out.glob("*.d"))],
              "artifacts": [entry(p) for p in artifacts], "undefined_strong_symbols": [],
              "optional_weak_runtime_hooks": optional_weak,
              "minimum_reserved_stack_bytes": 4096, "configured_heap_bytes": 0,
              "stack_high_water_measured": False, "SSC": "COMPILED_LINKED",
              "TwinCAT": "NOT_RUN", "HIL": "NOT_RUN", "power_stage": "NEVER_ENABLED"}
    if args.virtual_axes:
        result["spi_mhz"] = args.spi_mhz
        tags = [int(line.split()[0], 16) for line in symbols.splitlines()
                if line.split() and line.split()[-1].lstrip("_") == "ak_ssc_spi_mhz"]
        if len(tags) != 1:
            raise SystemExit("missing or ambiguous SPI clock symbol")
        result["spi_mhz_address"] = tags[0]
    evidence.write_text(json.dumps(result, indent=2) + "\n")
    print(args.device, "SSC: compile/link PASS, unresolved strong symbols 0; physical operation NOT RUN")
    print("Evidence:", evidence.relative_to(ROOT))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        raise SystemExit(str(error)) from error
