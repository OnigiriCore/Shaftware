"""Per-translation-unit switches for the fixed virtual-axis personality."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HAL = ROOT / "third_party" / "PeripheralCore"


def require_hal():
    if not (HAL / "tools/mcu.py").is_file():
        raise SystemExit("Missing PeripheralCore. Run git submodule update --init --recursive")
    if "mcu_hal_lan9253_pdi_open" not in (HAL / "include/mcu_hal/ethercat.h").read_text():
        raise SystemExit("Wrong PeripheralCore revision. Run git submodule update --init --recursive")


HOOKS = ("Application", "GenerateMapping", "InputMapping", "OutputMapping")


SPI_MHZ = (2, 8, 12, 16, 24)


def lab_folder(device, sync, spi_mhz):
    return (device.lower() + "-virtual" + ("-sync0" if sync else "") +
            (f"-spi{spi_mhz}" if spi_mhz != 2 else ""))


def device_name(sync):
    return "AK virtual axes " + ("Sync0" if sync else "FreeRun")


def lab_flags(source):
    flags = ["-DMCU_HAL_VIRTUAL_AXES=1", "-DMCU_HAL_LAN9253_BURST=1"]
    if source.name == "cia402appl.c":
        flags += [f"-DAPPL_{name}=sample_{name}" for name in HOOKS]
    return flags
