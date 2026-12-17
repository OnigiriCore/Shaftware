"""Decode the generated EEPROM and compare it to ESI and live host SSC SDO reads."""
import struct
import xml.etree.ElementTree as ET


def check(ok, what):
    if not ok:
        raise ValueError("lab consistency failure: " + what)


def number(value):
    return int(value.replace("#x", "0x"), 0)


def crosscheck(xml, data, transcript, sync):
    root = ET.fromstring(xml)
    d = root.find("./Descriptions/Devices/Device")
    hw = d.find("Type")
    lines = [line.split() for line in transcript.splitlines() if line.strip()]
    check(all((l[0] == "ID" and len(l) == 3) or (l[0] == "PDO" and len(l) == 5)
              or (l[0] == "NAME" and len(l) > 1) for l in lines), "malformed SDO capture")
    ids = tuple(int(line[2],16) for line in lines if line[0] == "ID")
    od = [(int(l[1]), int(l[2],16), int(l[3]), int(l[4],16))
          for l in lines if l[0] == "PDO"]
    check([l[1] for l in lines if l[0] == "ID"] == ["1","2","3","4"] and
          len(od) == 20, "incomplete SDO capture")
    check([" ".join(l[1:]) for l in lines if l[0] == "NAME"] == [d.findtext("Name")],
          "CoE 0x1008 name")
    check(tuple(number(x) for x in (root.findtext("Vendor/Id"), hw.get("ProductCode"),
                                    hw.get("RevisionNo"), hw.get("SerialNo"))) == ids, "XML identity")
    check(len(data) == int(d.findtext("Eeprom/ByteSize")) and len(data) >= 1024, "capacity")
    check(struct.unpack_from("<4I", data, 16) == ids, "SII identity/serial")
    check(struct.unpack_from("<HH", data, 124) == (len(data)//128-1, 1), "size and version")
    check(bytes.fromhex(d.findtext("Eeprom/ConfigData")) == data[:14], "ESC configuration")
    check(data[0] == 0x80 and not (data[1]&1) and bool(data[3]&8) == sync, "PDI")
    # Independent polynomial long division; crc8() in the encoder uses byte-wise steps.
    dividend = (int.from_bytes(data[:14], "big") ^ (255 << 104)) << 8
    while dividend.bit_length() > 8:
        dividend ^= 0x107 << (dividend.bit_length()-9)
    check(int.from_bytes(data[14:16],"little") == dividend, "CRC")
    cats = {}
    pos = 128
    while pos+2 <= len(data) and data[pos:pos+2] != b"\xff\xff":
        check(pos+4 <= len(data), "category header")
        code, words = struct.unpack_from("<HH", data, pos)
        end = pos+4+words*2
        check(end <= len(data) and code not in cats, "category length or duplicate")
        cats[code] = data[pos+4:end]
        pos = end
    check(pos+2 <= len(data) and all(b == 255 for b in data[pos:]), "SII terminator")
    check(set(cats) == {10,30,40,41,50,51} | ({60} if sync else set()), "category set")
    strings = [""]
    buf = cats[10]
    start = 1
    for _ in range(buf[0]):
        check(start < len(buf) and start+1+buf[start] <= len(buf), "string bounds")
        strings.append(buf[start+1:start+1+buf[start]].decode("ascii"))
        start += buf[start]+1
    def resolve(i):
        check(i < len(strings), "string reference")
        return strings[i]
    general = cats[30]
    check(len(general) == 32 and general[5] == 0x23 and general[11] == 4 and
          general[16:18] == b"\x11\0" and d.get("Physics") == "YY", "general")
    check(resolve(general[0]) == resolve(general[14]) == d.findtext("GroupType") and
          resolve(general[2]) == hw.text and resolve(general[3]) == d.findtext("Name"), "names")
    check(d.find("Mailbox").get("DataLinkLayer") == "1" and
          d.find("Mailbox/CoE").attrib == dict(SdoInfo="1", PdoAssign="0", PdoConfig="0",
          CompleteAccess="1", SegmentedSdo="1"), "CoE capabilities")
    check(cats[40][:3] == bytes([1,2,3]) and len(cats[41]) == 32, "FMMU/SM")
    check(struct.unpack_from("<5H",data,48) == (4096,128,4224,128,4), "CoE mailbox")
    sm = [(number(n.get("StartAddress")),number(n.get("DefaultSize")),number(n.get("ControlByte")))
          for n in d.findall("Sm")]
    check(sm == [(4096,128,38),(4224,128,34),(4352,26,100),(5120,26,32)], "XML SM")
    for i, fields in enumerate(sm):
        check(struct.unpack_from("<HH4B",cats[41],i*8) == fields+(0,1,i+1), "SII SM")
    check((d.find("Dc") is not None) == sync, "DC capability")
    if sync:
        check(number(d.findtext("Dc/OpMode/AssignActivate")) == 0x300 and
              len(cats[60]) == 24 and struct.unpack_from("<Hh",cats[60],14) == (0x300,1)
              and resolve(cats[60][18]) == d.findtext("Dc/OpMode/Name")
              and resolve(cats[60][19]) == d.findtext("Dc/OpMode/Desc"), "SYNC0")
    xml_entries, sii_entries = [], []
    dtype = {"UINT":6, "DINT":4, "INT":3, "SINT":2}
    for sm, direction, category in ((2,"RxPdo",51),(3,"TxPdo",50)):
        raw = cats[category]
        check(len(raw) == 96 and len(d.findall(direction)) == 2, "PDO count")
        for axis, pdo in enumerate(d.findall(direction)):
            start = 48*axis
            idx, count, channel = struct.unpack_from("<HBB",raw,start)
            check(channel == sm == int(pdo.get("Sm")) and count == len(pdo.findall("Entry")) == 5,
                  "assignment and count")
            check(pdo.get("Fixed") == pdo.get("Mandatory") == "1" and
                  struct.unpack_from("<H", raw, start+6)[0] == 0x13 and
                  resolve(raw[start+5]) == pdo.findtext("Name"), "PDO flags/name")
            for n,e in enumerate(pdo.findall("Entry"),1):
                obj, sub, _, code, width = struct.unpack_from("<HBBBB",raw,start+n*8)
                check(dtype.get(e.findtext("DataType")) == code and
                      resolve(raw[start+n*8+3]) == e.findtext("Name"), "wire type/name")
                sii_entries.append((sm,idx,n,(obj<<16)|(sub<<8)|width))
                value = number(e.findtext("Index"))<<16 | int(e.findtext("SubIndex"))<<8 | int(e.findtext("BitLen"))
                xml_entries.append((sm,number(pdo.findtext("Index")),n,value))
    check(od == xml_entries == sii_entries, "SSC/ESI/SII PDO object, order or width")


def verify_bundle(folder, readback=None):
    """Recheck a transported bundle and optionally compare a complete EEPROM dump."""
    import json
    from hashlib import sha256
    from twincat_lab import DEVICE, ROUTE, KEYS, check_hex, check_inputs
    m = json.loads((folder / "manifest.json").read_text())
    check(m["device"] == DEVICE and m["route"] == ROUTE and type(m["sync0"]) is bool, "target")
    check(m["mode"] in ("offline-only", "candidate"), "profile")
    files = {}
    for name in ("lab.xml", "lab.bin", "lab.hex", "dictionary.log"):
        files[name] = (folder / name).read_bytes()
        check(sha256(files[name]).hexdigest() == m["sha256"][name], name + " SHA-256")
    check(m["spi_mhz"] is not None, "missing SPI clock")
    check_hex(files["lab.hex"], m["spi_mhz"], m["spi_mhz_address"])
    data = files["lab.bin"]
    ids = tuple(m["identity"][key] for key in KEYS)
    check_inputs(ids, data[:14], len(data), m["sync0"], m["mode"] == "offline-only")
    check(ids == struct.unpack_from("<4I", data, 16) and len(data) == m["eeprom_bytes"]
          and data[:14].hex() == m["config_data"], "manifest identity/EEPROM")
    crosscheck(files["lab.xml"], data, files["dictionary.log"].decode(), m["sync0"])
    if readback is not None:
        raw = readback.read_bytes()
        check(len(raw) == len(data), "expected a full, raw EEPROM dump in bytes")
        if raw != data:
            n = next(i for i,b in enumerate(raw) if b != data[i])
            raise ValueError(f"EEPROM mismatch at byte 0x{n:04x}, word 0x{n//2:04x}")
    return m


if __name__ == "__main__":
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(description="Local file check only. No access to the board.")
    parser.add_argument("folder", type=Path)
    parser.add_argument("--readback", type=Path, help="full raw dump for byte comparison")
    args = parser.parse_args()
    try:
        result = verify_bundle(args.folder, args.readback)
    except (OSError, KeyError, IndexError, TypeError, ValueError, ET.ParseError) as error:
        raise SystemExit(str(error)) from error
    print(result["mode"], result["device"], "SYNC0" if result["sync0"] else "FreeRun",
          result["spi_mhz"], "MHz SPI, files consistent; XSD at generation:", result["xsd"])
    if result["mode"] == "offline-only":
        print("Synthetic IDs. DO NOT PROGRAM.")
    if args.readback:
        print("Dump identical to lab.bin.")
