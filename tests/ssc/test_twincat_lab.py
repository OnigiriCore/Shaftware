"""Offline regression and corruption tests. No SSC files or toolchain required."""
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import twincat_lab as lab
from verify_twincat_lab import crosscheck


def golden(sync):
    # Independent order, offsets and widths. Production check captures these via SDO.
    lines = ["NAME AK virtual axes " + ("Sync0" if sync else "FreeRun"),
             "ID 1 ffffffff", "ID 2 fffffffe", "ID 3 fffffffd", "ID 4 10203040"]
    for sm, index, fields in (
        (2, 0x1600, (0x60400010, 0x607a0020, 0x60ff0020, 0x60710010, 0x60600008)),
        (3, 0x1a00, (0x60410010, 0x60640020, 0x606c0020, 0x60770010, 0x60610008))
    ):
        for axis in range(2):
            for n, field in enumerate(fields, 1):
                lines.append(f"PDO {sm} {index+axis*16:x} {n} {field+axis*0x8000000:x}")
    return "\n".join(lines)


def build(sync=False, size=65536):
    cfg = bytes([128,2,0,12 if sync else 0]) + bytes(10)
    lab.check_inputs(lab.FIXTURE, cfg, size, sync, True)
    return (lab.esi(lab.FIXTURE, cfg, size, sync, "", True),
            lab.sii(lab.FIXTURE, cfg, size, sync), golden(sync))


class TwinCATLab(unittest.TestCase):
    def test_both_profiles(self):
        for size in (1024, 2048, 4096, 65536):
            for sync in (False, True):
                xml, data, log = build(sync, size)
                crosscheck(xml, data, log, sync)
                self.assertEqual(data[14:16], bytes([0x42 if sync else 0xc6, 0]))

    def test_esc_settings(self):
        cfg = bytearray.fromhex("8002000000000000000000000000")
        for pos, value in ((0,5), (0,0x82), (1,1), (1,8), (2,128), (3,12), (7,1), (12,4)):
            bad = cfg.copy()
            bad[pos] = value
            with self.assertRaises(ValueError):
                lab.check_inputs(lab.FIXTURE, bad, 2048, False, True)
        with self.assertRaises(ValueError):
            lab.check_inputs(lab.FIXTURE, cfg, 65536, True, True)
        cfg[3] = 12
        cfg[4] = 1
        with self.assertRaises(ValueError):
            lab.check_inputs(lab.FIXTURE, cfg, 65536, True, True)

    def test_identity_and_size(self):
        cfg = bytes([128,2]) + bytes(12)
        for ids in (lab.FIXTURE, (0,1,2,3), (1,0,2,3), (1,2,0,3), (1,2,3,-1),
                    (1,2,3,2**32), (True,2,3,4)):
            with self.assertRaises(ValueError):
                lab.check_inputs(ids, cfg, 2048, False, False)
        with self.assertRaises(ValueError):
            lab.check_inputs(lab.FIXTURE, cfg, 512, False, True)

    def test_mixed_files(self):
        xml, data, log = build()
        for old,new in ((b"10203040",b"10203041"), (b"6871",b"6872"),
                        (b'Fixed="1"',b'Fixed="0"'), (b'Size="26"', b'Size="27"')):
            with self.assertRaises(ValueError):
                crosscheck(xml.replace(old,new),data,log,False)
        for other in (log.replace("68710010","68710008"),log[:-17],
                      log.replace("ID 4", "ID 3"),log.replace("FreeRun","DC")):
            with self.assertRaises(ValueError):
                crosscheck(xml,data,other,False)
        with self.assertRaises(ValueError):
            crosscheck(xml,build(True)[1],log,False)

    def test_eeprom_corruption(self):
        xml, data, log = build(True)
        positions = [0,14,15,16,28,48,124,126,130,len(data)-1]
        p = 128
        while data[p:p+2] != b"\xff\xff":
            kind, words = struct.unpack_from("<HH", data, p)
            offsets = {30:(5,11,16), 40:(1,), 41:(0,26), 50:(6,8), 51:(6,12), 60:(14,16)}
            positions.extend(p+4+k for k in offsets.get(kind, ()))
            p += 4 + 2*words
        for i in positions:
            with self.subTest(byte=i), self.assertRaises(ValueError):
                bad = bytearray(data)
                bad[i] ^= 1
                crosscheck(xml,bytes(bad),log,True)

    def test_firmware_clock(self):
        base = b":0200000400807a\n"
        word = b":04bab4001800000076\n"
        end = b":00000001FF\n"
        lab.check_hex(base+word+end, 24, 0x80bab4)
        for clock, address in [(2,0x80bab4), (24,0xbab4), (25,0x80bab4), (24,0x80bab5)]:
            with self.assertRaises(ValueError):
                lab.check_hex(base+word+end, clock, address)
        with self.assertRaises(ValueError):
            lab.check_hex(base+word+word+end, 24, 0x80bab4)

    def test_hex(self):
        valid = b":01000000AA55\n:00000001FF\n"
        lab.check_hex(valid)
        for bad in (valid[14:], valid.replace(b"55",b"56"), valid[:-12], valid+valid):
            with self.assertRaises(ValueError):
                lab.check_hex(bad)


if __name__ == "__main__":
    unittest.main()
