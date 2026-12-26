#!/usr/bin/env python3
"""Build and exercise user-supplied SSC V5.13, without redistributing the stack.

The ESC model is an in-process peripheral model, not a real EtherCAT master.
Only the checked upstream sources are compiled; no generated substitute stack
or source patch is used. Build products and raw logs remain in ignored build/.
"""
from __future__ import annotations

import argparse
from ssc_lab_profile import HAL, ROOT, require_hal, lab_flags
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

SSC_FILES = (
    "ecatslv.c", "ecatappl.c", "mailbox.c", "ecatcoe.c", "coeappl.c",
    "sdoserv.c", "objdef.c", "cia402appl.c",
)
PORT_SOURCES = (ROOT / "compat/ssc/ssc_port.c", HAL / "src/core/time.c")
SCENARIOS = (
    "protocol", "segmented-ca", "invalid-sm", "dc-reject", "pdi-failure", "sm-stall",
    "clock-gap", "timer-wrap", "outside-guard", "allocation-exhaustion",
)


def resolve_ssc(root: Path) -> Path:
    """Resolve and hash-check the supplied source directory (no downloads)."""
    root = root.expanduser().resolve()
    source = root / "src" if (root / "src").is_dir() else root
    if source.resolve().is_relative_to(ROOT):
        raise ValueError("Keep licensed SSC sources outside this checkout")
    manifest = json.loads((ROOT / "compat/ssc/ssc_v5_13_hashes.json").read_text())
    bad = []
    for name, expected in manifest["files"].items():
        path = source / name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            bad.append(name)
    if bad:
        raise ValueError("SSC V5.13 source verification failed: " + ", ".join(bad))
    return source


def source_evidence(path: Path) -> dict:
    return {"name": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "bytes": path.stat().st_size}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ssc-root", type=Path, required=True)
    parser.add_argument("--cc", default=os.environ.get("CC", "cc"))
    parser.add_argument("--sanitizers", action="store_true")
    parser.add_argument("--virtual-axes", action="store_true")
    parser.add_argument("--sync0", action="store_true", help="polled AL event lab variant")
    parser.add_argument("--match-build", type=Path, help="reuse the identity of a target lab build")
    parser.add_argument("--timer-irq", action="store_true", help="offline two-axis SCCP1 timer experiment")
    parser.add_argument("--rate-khz", type=int, choices=(40,100))
    parser.add_argument("--motorbench", type=Path, help="external motorBench 2.50 input tree")
    args = parser.parse_args()
    if args.timer_irq and not (args.virtual_axes and args.rate_khz and args.motorbench):
        parser.error("timer profile requires --virtual-axes --motorbench --rate-khz")
    if not args.timer_irq and (args.motorbench or args.rate_khz):
        parser.error("timer options require --timer-irq")
    require_hal()
    if args.sync0 and not args.virtual_axes:
        parser.error("--sync0 requires --virtual-axes")
    source = resolve_ssc(args.ssc_root)
    out = ROOT / "build" / ("ssc-host-sanitized" if args.sanitizers else "ssc-host")
    scenarios = SCENARIOS
    if args.virtual_axes:
        out = out.with_name(out.name + "-virtual")
        scenarios = ("virtual", "sweep", "bad-size", "pdi-failure", "clock-gap", "timer-wrap", "sm-stall")
    if args.sync0:
        out = out.with_name(out.name + "-sync0")
    if args.timer_irq:
        out = out.with_name(out.name+f"-multirate-r8-{args.rate_khz}k-direct-tuned-irq")
    out.mkdir(parents=True, exist_ok=True)
    (out / "dictionary.log").unlink(missing_ok=True)
    evidence_path = out / "evidence.json"
    evidence_path.unlink(missing_ok=True)
    executable = out / "ssc_host"
    executable.unlink(missing_ok=True)
    version = subprocess.check_output([args.cc, "--version"], text=True)
    common = [args.cc, "-std=c11", "-O1", "-g", "-Wall", "-Wextra",
              "-fno-omit-frame-pointer", "-fno-pie", "-fno-strict-aliasing",
              "-I" + str(ROOT / "include"), "-I" + str(HAL / "include"), "-I" + str(ROOT / "compat/ssc"),
              "-I" + str(source), "-include", str(ROOT / "compat/ssc/ssc_config.h")]
    sanitizer_flags = ["-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if args.sanitizers else []
    common += sanitizer_flags
    sources = [source / name for name in SSC_FILES]
    sources += list(PORT_SOURCES)
    sources += [(ROOT / "experiments/shaft/direct.c" if args.timer_irq else HAL / "src/core/lan9253_esc.c"), ROOT / "tests/ssc/test_ssc_stack.c"]
    if args.virtual_axes:
        sources += [ROOT / "compat/ssc/virtual_axes.c", HAL / "src/core/foc_core.c"]
    if args.sync0:
        common.append("-DMCU_HAL_LAB_SYNC0=1")
        scenarios = ("dc-virtual", "dc-loss", "bad-size", "pdi-failure", "clock-gap")
    if args.virtual_axes:
        scenarios = ("dictionary", "burst", "wrong-sii", "emulation", "tracking") + scenarios
    if args.timer_irq:
        from shaft_motor import prepare_timer
        prepare_timer(args.motorbench,out,HAL)
        common.extend(["-DSHAFT_IRQ=1","-DSHAFT_MULTIRATE=1",f"-DSHAFT_KHZ={args.rate_khz}",
                       "-DSHAFT_DIRECT=1","-DSHAFT_TUNED_CSP=1","-DSHAFT_WAVE4=1",
                       "-DSHAFT_CURRENT_BACKEND=1","-I"+str(out)])
        sources.append(ROOT/"experiments/shaft/r8_current.c")
        if not args.sync0:
            common.append("-DSHAFT_HOST_AB=1")
        scenarios = (("dc-125","dc-62","dc-wire","dc-loss") if args.sync0 else
                     ("virtual","circle","clock-gap","pdi-failure","circle-ff"))
    if args.match_build:
        evidence = json.loads(args.match_build.read_text())
        if (evidence.get("timer_irq",False), evidence.get("rate_khz")) != (args.timer_irq,args.rate_khz):
            raise ValueError("timer profile mismatch")
        if not args.virtual_axes or not evidence["virtual_axes"] or evidence["sync0"] != args.sync0:
            raise ValueError("incompatible target build")
        for name, key in zip(("VENDOR_ID","PRODUCT_CODE","REVISION_NUMBER","SERIAL_NUMBER"),
                             ("vendor_id","product_code","revision","serial")):
            common.append(f"-D{name}={int(evidence['identity'][key])}u")
    commands = []
    objects = []
    with (out / "build.log").open("w") as log:
        log.write(version)
        for index, path in enumerate(sources):
            obj = out / f"{index:02d}_{path.stem}.o"
            flags = [] if path.parent == source else ["-Werror"]
            if args.virtual_axes:
                flags += lab_flags(path)
            cmd = common + flags + ["-c", str(path), "-o", str(obj)]
            commands.append(cmd)
            log.write("COMMAND " + repr(cmd) + "\n")
            log.flush()
            subprocess.run(cmd, check=True, stdout=log, stderr=subprocess.STDOUT, cwd=ROOT)
            objects.append(obj)
        cmd = [args.cc, "-no-pie", *sanitizer_flags, *map(str, objects), *(["-lm"] if args.timer_irq else []), "-o", str(executable)]
        commands.append(cmd)
        log.write("COMMAND " + repr(cmd) + "\n")
        log.flush()
        subprocess.run(cmd, check=True, stdout=log, stderr=subprocess.STDOUT, cwd=ROOT)
    results = []
    env = dict(os.environ)
    env.setdefault("ASAN_OPTIONS", "detect_leaks=1:abort_on_error=1")
    for scenario in scenarios:
        result = subprocess.run([str(executable), scenario], cwd=ROOT, env=env,
                                text=True, capture_output=True, timeout=30)
        (out / f"{scenario}.log").write_text(result.stdout + result.stderr)
        results.append({"scenario": scenario, "returncode": result.returncode})
        print(result.stdout.strip() or f"{scenario}: exit {result.returncode}", flush=True)
        if result.returncode:
            print(result.stderr, file=sys.stderr)
            raise SystemExit(result.returncode)
    evidence = {
        "timer_irq": args.timer_irq, "rate_khz": args.rate_khz, "tuned_csp": args.timer_irq,
        "direct_pdi": args.timer_irq,
        "generated_inputs": [source_evidence(out/n) for n in ("motors.json","shaft_gains.h","shaft_wave.inc")]
                            if args.timer_irq else [],
        "scope": "real SSC -> MCU_HAL SSC port -> real LAN9253 PDI -> SPI/ESC model",
        "ssc": "5.13", "source_modified": False, "sanitizers": args.sanitizers,
        "compiler": version, "commands": commands,
        "ASAN_OPTIONS": env["ASAN_OPTIONS"] if args.sanitizers else None,
        "sources": [source_evidence(path) for path in sources],
        "configuration": source_evidence(ROOT / "compat/ssc/ssc_config.h"),
        "executable": source_evidence(executable), "results": results,
        "TwinCAT": "NOT_RUN", "physical_EtherCAT": "NOT_RUN",
        "DC": "AL_EVENT_MODEL" if args.sync0 else "DISABLED", "motor_or_power_stage": "NOT_RUN",
    }
    evidence_path.write_text(json.dumps(evidence, indent=2) + "\n")
    print(f"SSC host validation complete: {evidence_path.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit(str(exc)) from exc
