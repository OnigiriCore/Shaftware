<img align="right" src="docs/icon.svg" width="104" alt="Shaftware">

# Shaftware

**Software that moves hardware.**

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
