<img align="right" src="docs/icon.svg" width="104" alt="Shaftware">

# Shaftware

[![Public regression](https://github.com/OnigiriCore/Shaftware/actions/workflows/regression.yml/badge.svg?branch=main)](https://github.com/OnigiriCore/Shaftware/actions/workflows/regression.yml)

**Run two virtual motor axes on one dsPIC33AK.**

[日本語](README.ja.md) · [Host quick start](#start-without-a-board-or-ssc) · [40 kHz and motor identification](#rl40) · [100 kHz experiment](#100-khz-dual-axis-current-loop)

| RL40 loop | Rate | Updates per simulated millisecond |
|---|---:|---:|
| Current | 40 kHz | 40 |
| Speed | 10 kHz | 10 |
| Position | 4 kHz | 4 |

Fit R, Ld and Lq from CSV, generate Q15 gains and replay 125 µs commands on the host.
These are scheduled rates. Hardware timing remains unmeasured.

Build and test a two-axis CiA 402 application on dsPIC33AK512MPS512 and LAN9253.
The current firmware runs the EtherCAT stack, fixed-point current control and
a simulated three-phase load on the MCU. It has **no physical motor outputs**.
Keep the inverter and motor disconnected.

[日本語・配線と試験手順](docs/EV80L65A_TWINCAT_HIL_JA.md) · [MCU_HAL](https://github.com/OnigiriCore/Onigiri_PeripheralCore) · [License](LICENSE)

| Interface | Implemented scope |
|---|---|
| EtherCAT | Two fixed 13-byte PDOs in each direction, CoE, FreeRun and polled Sync0 |
| Axis control | CSP (8), CSV (9), CST (10), independent quick stop |
| Plant | Q15 current loop, three-phase RL model and viscous inertia. One virtual ms per accepted SM2 update |
| SPI1 | Mode 0, 2 MHz by default, optional 8 / 12 / 16 / 24 MHz profiles |
| Validation | Host models and exact-device XC-DSC builds. Board timing, TwinCAT OP and conformance pending |

## Two-axis code size

The stack-free RL40 scheduler and FOC were linked for dsPIC33AK512MPS512 with XC-DSC 4.00 and MP DFP 1.6.273. Only the PeripheralCore revision changed.

| Optimization | Previous `c4c1edf4` | Current pin | Change |
|---|---:|---:|---:|
| `-O1` | 7,556 B | 7,544 B | −12 B |
| `-O3` | 9,788 B | 9,816 B | +28 B |

These are allocated executable sections in the compute ELF. The timer, SPI/DMA and PDI sources compile separately. Run [the target check](tools/check_rl40_target.py) with the [RL40 setup](#rl40). Measure timing on hardware before choosing an optimization level.

## 100 kHz dual-axis current loop

The [offline timer experiment](docs/AK512_TIMER_100K_JA.md) runs both virtual
axes on a 10 µs grid, with 10 kHz speed and 4 kHz position updates. The
100 kHz Sync0 build at O3 used **1,732 of 1,920 modeled CPU cycles** in the
extended stress test. The model includes SPI DMA contention and foreground
interrupt masking. Board timing and EtherCAT throughput remain unmeasured.

The default application above still steps on an accepted SM2 update.
The timer experiment uses synthetic IDs, separate build directories and
external, locally supplied dependencies. **Never flash its output.**

## Start without a board or SSC

Use Python 3.10+, Git and a C11 compiler on Linux.

```sh
git clone --recurse-submodules https://github.com/OnigiriCore/Shaftware.git
cd Shaftware
python3 -m unittest discover -s tests/ssc -v
python3 third_party/PeripheralCore/tools/mcu.py host
```

For an existing clone run `git submodule update --init --recursive`.
The first suite exercises SPI deadlines, the FIFO model, clock tags, XML and
EEPROM consistency. The second checks portable FOC math and LAN9253 transfers.
Neither command needs network access after checkout.

## Test the stack on the host

Obtain an authorized **Beckhoff SSC V5.13** separately through the
[EtherCAT Technology Group](https://www.ethercat.org/en/downloads.html).
Extract it outside this checkout. Set `SSC_ROOT` to the directory containing
`src/`. The build checks the source hashes before compilation. Use the
original inputs and keep any generated files local.

```sh
python3 tools/build_ssc_host.py --ssc-root "$SSC_ROOT" --virtual-axes --sanitizers
python3 tools/build_ssc_host.py --ssc-root "$SSC_ROOT" --virtual-axes --sync0 --sanitizers
```

Read `tracking.log` under `build/ssc-host-sanitized-virtual/` or its
`-sync0` variant. The real stack uses an in-process SPI/ESC model here.
The separate FreeRun `sweep.log` exercises the application directly after OP.

## Build an offline evaluation set

Use MPLAB XC-DSC 4.00 and dsPIC33AK-MP_DFP 1.6.273. Set `XCDSC_ROOT` to
the parent of the compiler's bin directory and `DSPIC33AK_MP_DFP_ROOT` to
the pack directory containing the PDSC and xc16 directory. With lxml
installed, point `ESI_XSD` at a local EtherCATInfo.xsd with its dependencies.

```sh
python3 tools/twincat_lab.py --ssc-root "$SSC_ROOT" --fixture --xsd "$ESI_XSD"
python3 tools/verify_twincat_lab.py build/twincat/offline-only/33ak512mps512-virtual
```

**Never program fixture output.** It uses synthetic IDs. Before hardware tests,
confirm the EEPROM, ConfigData, authorized IDs and board routing. Follow the
[hardware guide](docs/EV80L65A_TWINCAT_HIL_JA.md) for the candidate profile,
readback and stop conditions. Start with FreeRun at 2 MHz. The 24 MHz setting
is an unmeasured option. A 132-byte exchange takes at least 44 µs at that
clock before software overhead and wait states.

## Where the code lives

- [Virtual axes](compat/ssc/virtual_axes.c) handles PDO mapping, feedback and the plant.
- [Stack port](compat/ssc/ssc_port.c) maps the externally supplied stack to the HAL.
- [Board backend](targets/dspic33ak512mps512/ssc_lab_main.c) provides Timer1 and SPI1.
- [PeripheralCore](third_party/PeripheralCore) supplies FOC, time, SPI contracts
  and the LAN9253 PDI driver at a pinned revision.

## Distribution

The original files in this repository use [Apache-2.0](LICENSE). See [NOTICE](NOTICE).
The [SSC agreement](https://www.beckhoff.com/media/downloads/slave-stack-code/ethercat_ssc_license.pdf)
and any applicable product and conformance obligations are separate.
Do not commit the stack, its CiA 402 sample, generated code, toolchains,
device packs, firmware, EEPROM dumps or device-specific identity files.

<a id="rl40"></a>

## 40 kHz native virtual axes and automatic motor identification

Use a public checkout with its pinned PeripheralCore submodule, Python 3.10+
and a C11 compiler. The following regression runs offline after checkout:

```sh
git submodule update --init --recursive
python3 -m unittest discover -s tests/ssc -v
python3 third_party/PeripheralCore/tools/mcu.py host
```

Generate a new synthetic acquisition once, then replay it as often as needed:

```sh
python3 tools/shaft_identify.py build/example.csv --demo --out build/fit
python3 tools/shaft_identify.py build/example.csv --out build/fit
```

For your own CSV use the exact header `axis,dq,time_us,voltage_v,current_a`.
Provide at least 128 rows per channel (axis 0 and 1, each d and q), time
starting at zero with 25 us steps per channel. At locked rotor, sample
current at the start of each held voltage interval. Vary excitation through
the final quarter. The virtual profile assumes 10 A full scale and a 24 V
bus. Keep captures and generated files outside version control.

The tool fits a discrete RL model with an offset per channel, checks
polarity, excitation, sample continuity, d/q resistance agreement and
open-loop replay on the reserved quarter (10 mA peak limit). Both the
one-step training check and the held-out replay use the exported common
resistance and d/q inductances, without the fitted offsets. It writes
R in ohms, Ld and Lq in henries and Q15 PI coefficients for a 350 Hz
design to motors.json and shaft_rl.h. Use results only from a successful
run. The tool neither excites hardware nor estimates mechanical parameters.

The host test feeds the generated coefficients into the same virtual axis
code and native FOC used by this profile. It exercises 800 paired PDOs at
125 us, 40/10/4 kHz current/speed/position scheduling, timer wrap, timeout,
rearm and paired fault handling with test object storage. In RL40 a gap
of three Sync0 periods or more latches expiry even if the next command
arrives between timer ticks. Disable both axes before rearming. This checks
logical time only. No SSC, network traffic or measured timing is simulated.

For an optional stack-free target check, set XCDSC_ROOT to the XC-DSC 4.00
installation and DSPIC33AK_MP_DFP_ROOT to the MP DFP 1.6.273 pack root.
Run `python3 tools/check_rl40_target.py`. The O1 and O3 probes link the
two-axis scheduler and native FOC for dsPIC33AK512MPS512. Real device
timer, SPI/DMA and direct PDI units are compiled separately. No objects
from the host SSC test double are used. This is a build check only.

Optional full compile/link with separately supplied SSC, XC-DSC 4.00
and MP DFP 1.6.273, using the offline fixture identity only:

```sh
python3 tools/build_ak_ssc.py --ssc-root "$SSC_ROOT" --communication-bringup \
  --virtual-axes --timer-irq --rate-khz 40 --spi-mhz 24 --sync0 \
  --rl40 build/example.csv --vendor-id 0xffffffff --product-code 0xfffffffe \
  --revision 0xfffffffd --serial 0x10203040
```

The RL40 Sync0 profile compiled and linked with external SSC V5.13 at both `-O1` and `-O3` (add `--lab-o3`). **Never flash the fixture image.**

This opt-in profile uses no motorBench input. The external PI profiles
are separate. Target scheduling margin, EtherCAT OP, HIL and physical
motor operation are unverified. Keep the power stage disconnected.
