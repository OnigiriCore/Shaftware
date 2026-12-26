#!/usr/bin/env python3
"""Build one motorless SSC target, its ESI and its LAN9253 SII. Offline only."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

from ssc_lab_profile import device_name, lab_folder, SPI_MHZ

ROOT = Path(__file__).resolve().parents[1]
KEYS = ("vendor_id", "product_code", "revision", "serial")
DEVICE = "33AK512MPS512"
ROUTE = "EV80L65A-mikroBUS-B"
FIXTURE = (0xffffffff, 0xfffffffe, 0xfffffffd, 0x10203040)
SM = ((0x1000, 128, 0x26, "MBoxOut"), (0x1080, 128, 0x22, "MBoxIn"),
      (0x1100, 26, 0x64, "Outputs"), (0x1400, 26, 0x20, "Inputs"))
RX = ((0x6040, "Controlword"), (0x607a, "Target position"),
      (0x60ff, "Target velocity"), (0x6071, "Target torque"), (0x6060, "Mode"))
TX = ((0x6041, "Statusword"), (0x6064, "Actual position"),
      (0x606c, "Actual velocity"), (0x6077, "Actual torque"), (0x6061, "Mode display"))
TYPES = (("UINT", 6, 16), ("DINT", 4, 32), ("DINT", 4, 32), ("INT", 3, 16), ("SINT", 2, 8))
DC_DESC = "Sync0 via AL event"


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def crc8(data):
    crc = 255
    for octet in data:
        crc ^= octet
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc


def check_inputs(ids, cfg, size, sync, fixture):
    require(len(ids) == 4 and all(type(i) is int and 0 <= i <= 0xffffffff for i in ids),
            "expected four uint32 identity fields")
    require(all(ids[:3]), "vendor, product and revision must be provisioned")
    require((fixture and tuple(ids) == FIXTURE) or
            (not fixture and 0xffffffff not in ids[:3]), "invalid or test identity")
    require(size in (1024, 2048, 4096, 8192, 16384, 32768, 65536), "unsupported EEPROM capacity")
    require(len(cfg) == 14 and cfg[0] == 0x80 and not cfg[1] & 0x8d,
            "need 14-byte indirect SPI config with device emulation off")
    require(not cfg[2] & 0xf8 and not any(cfg[6:8]+cfg[12:14]) and
            not int.from_bytes(cfg[10:12], 'little') & ~0xc0c0, "reserved bits or GPIO mode")
    require((sync and cfg[3] & 0xfc == 0x0c and cfg[4:6] == bytes(2)) or
            (not sync and cfg[3] == 0), "SYNC0 requires AL event mapping and acknowledge mode")


def pdos():
    for sm, base, group in ((2, 0x1600, RX), (3, 0x1a00, TX)):
        for a in range(2):
            yield sm, base + 16*a, f"Axis {a+1} {SM[sm][3]}", [
                (obj + 0x800*a, f"A{a+1} {name}", *fmt)
                for (obj, name), fmt in zip(group, TYPES)]


def esi(ids, cfg, size, sync, vendor, fixture):
    def tag(node, key, value=None, **attrs):
        el = ET.SubElement(node, key, attrs)
        if value is not None:
            el.text = str(value)
        return el
    root = ET.Element("EtherCATInfo", Version="1.6")
    v = tag(root, "Vendor")
    tag(v, "Id", f"#x{ids[0]:08X}")
    tag(v, "Name", "OFFLINE TEST" if fixture else vendor)
    desc = tag(root, "Descriptions")
    group = tag(tag(desc, "Groups"), "Group")
    tag(group, "Type", "AK_LAB")
    tag(group, "Name", "Virtual drives")
    d = tag(tag(desc, "Devices"), "Device", Physics="YY")
    label = device_name(sync)
    tag(d, "Type", label, ProductCode=f"#x{ids[1]:08X}", RevisionNo=f"#x{ids[2]:08X}",
        SerialNo=f"#x{ids[3]:08X}", CheckRevisionNo="EQ")
    tag(d, "Name", label)
    tag(d, "GroupType", "AK_LAB")
    tag(tag(d, "Profile"), "ProfileNo", 402)
    for role in ("Outputs", "Inputs", "MBoxState"):
        tag(d, "Fmmu", role)
    for address, length, ctl, role in SM:
        tag(d, "Sm", role, StartAddress=f"#x{address:04X}", DefaultSize=str(length),
            ControlByte=f"#x{ctl:02X}", Enable="1")
    for sm, idx, name, fields in pdos():
        p = tag(d, "RxPdo" if sm == 2 else "TxPdo", Fixed="1", Mandatory="1", Sm=str(sm))
        tag(p, "Index", f"#x{idx:04X}")
        tag(p, "Name", name)
        for obj, title, dtype, _, bits in fields:
            e = tag(p, "Entry")
            tag(e, "Index", f"#x{obj:04X}")
            tag(e, "SubIndex", 0)
            tag(e, "BitLen", bits)
            tag(e, "Name", title)
            tag(e, "DataType", dtype)
    tag(tag(d, "Mailbox", DataLinkLayer="1"), "CoE", SdoInfo="1", PdoAssign="0",
        PdoConfig="0", CompleteAccess="1", SegmentedSdo="1")
    if sync:
        op = tag(tag(d, "Dc"), "OpMode")
        tag(op, "Name", "DC")
        tag(op, "Desc", DC_DESC)
        tag(op, "AssignActivate", "#x0300")
        tag(op, "CycleTimeSync0", 0, Factor="1")
    ep = tag(d, "Eeprom")
    tag(ep, "ByteSize", size)
    tag(ep, "ConfigData", cfg.hex().upper())
    ET.indent(root)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def sii(ids, cfg, size, sync):
    # ESC fixed area in words, then variable categories with byte-sized indices.
    data = bytearray(128)
    data[:14] = cfg
    data[14] = crc8(cfg)
    struct.pack_into("<4I", data, 16, *ids)
    struct.pack_into("<5H", data, 48, *SM[0][:2], *SM[1][:2], 4)
    struct.pack_into("<2H", data, 124, size//128-1, 1)
    names = []
    def string(value):
        if value not in names:
            names.append(value)
        return 1 + names.index(value)
    def category(kind, body):
        if len(body) % 2:
            body += bytes(1)
        data.extend(struct.pack("<HH", kind, len(body)//2) + body)
    general = bytearray(32)
    general[0] = string("AK_LAB")
    general[14] = general[0]
    general[2] = general[3] = string(device_name(sync))
    general[11] = 4  # mailbox at data link layer
    general[5] = 0x23  # CoE SDO, SDO information and CompleteAccess
    general[16] = 0x11  # two Y ports
    mapping = {2: bytearray(), 3: bytearray()}
    for sm, idx, title, fields in pdos():
        mapping[sm] += struct.pack("<HBBBBH", idx, len(fields), sm, 0, string(title), 0x13)
        for obj, name, _, code, bits in fields:
            mapping[sm] += struct.pack("<HBBBBH", obj, 0, string(name), code, bits, 0)
    dc = b""
    if sync:
        dc = struct.pack("<IiihHhBB4x", 0, 0, 0, 0, 0x300, 1, string("DC"), string(DC_DESC))
    category(10, bytes([len(names)]) + b"".join(bytes([len(n)]) + n.encode("ascii") for n in names))
    category(30, general)
    category(40, bytes([1, 2, 3, 0xff]))
    category(41, b"".join(struct.pack("<HH4B", address, length, ctl, 0, 1, i+1)
                          for i, (address, length, ctl, _) in enumerate(SM)))
    category(50, mapping[3])
    category(51, mapping[2])
    if sync:
        category(60, dc)
    data.extend(b"\xff\xff")
    require(len(data) <= size, "SII exceeds EEPROM capacity")
    return bytes(data).ljust(size, b"\xff")


def hex_window(data, address, width):
    """Validate XC-DSC HEX and extract one contiguous byte range across records."""
    require(type(address) is int and 0 <= address <= (1<<32)-width and
            0 <= width <= 1024, "invalid HEX window")
    tag = {}
    upper = 0
    records = data.decode("ascii").splitlines()
    require(records and records[-1].lower() == ":00000001ff", "missing HEX EOF")
    total = 0
    for i, line in enumerate(records):
        raw = bytes.fromhex(line[1:])
        require(line.startswith(":") and len(raw) >= 5 and raw[0]+5 == len(raw) and
                not sum(raw) % 256, "bad HEX record")
        require(raw[3] != 1 or i == len(records)-1, "early EOF")
        require(raw[3] in (0, 1, 4), "unsupported HEX record")
        if raw[3] == 4:
            require(raw[:3] == bytes([2,0,0]), "invalid linear address")
            upper = int.from_bytes(raw[4:6], "big") << 16
        if raw[3] == 0:
            total += raw[0]
            start = upper + int.from_bytes(raw[1:3], "big")
            if width and start < address+width and start+raw[0] > address:
                for a in range(max(start, address), min(start+raw[0], address+width)):
                    require(a not in tag, "overlapping HEX records")
                    tag[a] = raw[4+a-start]
    require(total > 0 and len(tag)==width, "missing firmware data")
    return bytes(tag[k] for k in sorted(tag))


def check_hex(data, spi_mhz=None, spi_address=None):
    if spi_mhz is None:
        hex_window(data,0,0)
        return
    require(type(spi_mhz) is int and spi_mhz in SPI_MHZ, "invalid SPI clock")
    require(hex_window(data,spi_address,4) == struct.pack("<I",spi_mhz),
            "firmware SPI clock mismatch")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--ssc-root", type=Path, required=True)
    ap.add_argument("--device", choices=[DEVICE], default=DEVICE)
    ap.add_argument("--spi-mhz", type=int, choices=SPI_MHZ, default=2,
                    help="nominal SPI1 SCK, 2 MHz reset clock or opt-in PLL1 profiles")
    ap.add_argument("--sync0", action="store_true")
    ap.add_argument("--xsd", type=Path, help="optional local EtherCATInfo.xsd with dependencies")
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--fixture", action="store_true", help="offline synthetic IDs, never flash")
    mode.add_argument("--profile", type=Path, help="local board/identity JSON outside source control")
    args = ap.parse_args()
    sync = args.sync0
    folder = lab_folder(args.device, sync, args.spi_mhz)
    mode = "offline-only" if args.fixture else "candidate"
    dest = ROOT / "build" / "twincat" / mode / folder
    dest.mkdir(parents=True, exist_ok=True)
    for name in ("manifest.json", "lab.hex", "lab.xml", "lab.bin", "dictionary.log"):
        (dest / name).unlink(missing_ok=True)
    if args.fixture:
        ids, size, vendor = FIXTURE, 65536, "OFFLINE TEST"
        cfg = bytes([0x80, 2, 0, 12 if sync else 0]) + bytes(10)
    else:
        profile = json.loads(args.profile.read_text())
        require(profile["device"] == args.device and profile["sync0"] is sync, "profile mismatch")
        require(profile["route"] == ROUTE,
                "pin route mismatch")
        ids = tuple(int(str(profile[k]), 0) for k in KEYS)
        vendor, size = profile["vendor_name"], profile["eeprom_bytes"]
        require(type(size) is int and isinstance(vendor, str) and vendor.strip(), "invalid profile")
        cfg = bytes.fromhex(profile["config_data"])
    check_inputs(ids, cfg, size, sync, args.fixture)
    switches = ["--virtual-axes"] + (["--sync0"] if sync else [])
    common = ["--ssc-root", str(args.ssc_root.resolve())] + switches
    subprocess.run([sys.executable, "tools/build_ak_ssc.py", *common, "--device", args.device,
                    "--spi-mhz", str(args.spi_mhz),
                    "--communication-bringup", "--vendor-id", str(ids[0]), "--product-code", str(ids[1]),
                    "--revision", str(ids[2]), "--serial", str(ids[3])], cwd=ROOT, check=True)
    evidence = ROOT / "build" / folder / "build-evidence.json"
    build = json.loads(evidence.read_text())
    require(build["identity"] == dict(zip(KEYS, ids)) and build["device"] == args.device and
            build["spi_mhz"] == args.spi_mhz and build["sync0"] is sync and build["virtual_axes"] and
            build["entry_point"] == "communication_bringup", "wrong firmware profile")
    for item in build["artifacts"]:
        require(digest(Path(item["path"]).read_bytes()) == item["sha256"], "stale build artifact")
    fw = (evidence.parent / "lab.hex").read_bytes()
    check_hex(fw, args.spi_mhz, build["spi_mhz_address"])
    xml = esi(ids, cfg, size, sync, vendor, args.fixture)
    binary = sii(ids, cfg, size, sync)
    from verify_twincat_lab import crosscheck
    subprocess.run([sys.executable, "tools/build_ssc_host.py", *common, "--match-build", str(evidence)],
                   cwd=ROOT, check=True)
    log = ROOT / "build" / ("ssc-host-virtual" + ("-sync0" if sync else "")) / "dictionary.log"
    crosscheck(xml, binary, log.read_text(), sync)
    if args.xsd:
        from lxml import etree
        parser = etree.XMLParser(no_network=True, resolve_entities=False)
        etree.XMLSchema(etree.parse(str(args.xsd), parser)).assertValid(etree.fromstring(xml, parser))
    files = {"lab.xml": xml, "lab.bin": binary, "lab.hex": fw, "dictionary.log": log.read_bytes()}
    for name, data in files.items():
        (dest / name).write_bytes(data)
    manifest = dict(device=args.device, route=ROUTE, mode=mode, sync0=sync,
                    spi_mhz=build["spi_mhz"], spi_mhz_address=build["spi_mhz_address"],
                    identity=build["identity"],
                    eeprom_bytes=size, config_data=cfg.hex(), dfp=build["dfp_version"], xsd="PASS" if args.xsd else "NOT_RUN",
                    twincat="NOT_RUN", hardware="NOT_RUN", od_check="HOST_SSC",
                    source_evidence=digest(evidence.read_bytes()),
                    sha256={n:digest(data) for n, data in files.items()})
    (dest / "manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    print(dest.relative_to(ROOT), "offline consistency PASS; no HIL or hardware access")


if __name__ == "__main__":
    try:
        main()
    except (KeyError, ValueError, TypeError, OSError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"lab generation failed: {error}") from error
