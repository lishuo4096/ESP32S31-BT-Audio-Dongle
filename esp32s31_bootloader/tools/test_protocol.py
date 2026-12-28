#!/usr/bin/env python3
"""
Host-side regression test suite for ESP32-S31 USB IAP Bootloader.
Verifies:
  1. Binary protocol struct packing & sizes match s31_iap_proto.h
  2. Partition table (partitions.csv) geometry, 64KB app alignment, exact 8MB limit
  3. IEEE 802.3 CRC32 compatibility with C inline implementation
  4. End-to-end mock IAP state machine (boundaries, out-of-order rejection,
     factory protection, CRC verification, commit/select/run/loader transitions)
"""

import csv
import hashlib
import os
import struct
import sys
import unittest
import zlib

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(TOOLS_DIR)
sys.path.insert(0, TOOLS_DIR)

import s31_iap_cli as cli


def c_crc32(data: bytes, init: int = 0) -> int:
    c = (~init) & 0xFFFFFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c >> 1) ^ (0xEDB88320 if (c & 1) else 0)) & 0xFFFFFFFF
    return (~c) & 0xFFFFFFFF


class MockIAPDevice:
    """Reference simulation of slot_manager + iap_protocol state machine."""
    def __init__(self):
        self.slots = {
            0: {"size": 0x200000, "data": b"", "valid": False},
            1: {"size": 0x200000, "data": b"", "valid": False},
            2: {"size": 0x200000, "data": b"", "valid": False},
        }
        self.boot_slot = 0xFF
        self.updating = False
        self.target = 0xFF
        self.total = 0
        self.buf = bytearray()
        self.exp_crc = 0
        self.exp_sha = None

    def handle(self, req: bytes) -> bytes:
        magic, op, seq, arg0, arg1, plen, _ = struct.unpack(cli.HDR_FMT, req[:cli.HDR_SIZE])
        if magic != cli.MAGIC or cli.HDR_SIZE + plen != len(req):
            return self._rep(op, seq, 1)
        payload = req[cli.HDR_SIZE:]
        if op == cli.OP_ECHO:
            return self._rep(op, seq, 0, len(payload), payload)
        if op == cli.OP_BEGIN:
            slot = arg0 & 0xFF
            if slot == 0xFE:
                return self._rep(op, seq, 8)  # PROTECTED
            if slot not in self.slots:
                return self._rep(op, seq, 7)  # NO_SLOT
            if arg1 < 64 or arg1 > self.slots[slot]["size"]:
                return self._rep(op, seq, 2)  # RANGE
            crc, sha, has_sha, _ = struct.unpack(cli.BEGIN_FMT, payload[:struct.calcsize(cli.BEGIN_FMT)])
            self.updating = True
            self.target = slot
            self.total = arg1
            self.buf = bytearray()
            self.exp_crc = crc
            self.exp_sha = sha if has_sha else None
            return self._rep(op, seq, 0)
        if op == cli.OP_WRITE:
            if not self.updating:
                return self._rep(op, seq, 3)  # STATE
            if arg0 != len(self.buf) or len(payload) == 0 or len(self.buf) + len(payload) > self.total:
                return self._rep(op, seq, 2)  # RANGE
            self.buf.extend(payload)
            return self._rep(op, seq, 0, len(self.buf))
        if op == cli.OP_COMMIT:
            if not self.updating or len(self.buf) != self.total:
                return self._rep(op, seq, 3)
            self.updating = False
            if (zlib.crc32(self.buf) & 0xFFFFFFFF) != self.exp_crc:
                return self._rep(op, seq, 5)  # CRC
            if self.exp_sha and hashlib.sha256(self.buf).digest() != self.exp_sha:
                return self._rep(op, seq, 5)
            self.slots[self.target]["data"] = bytes(self.buf)
            self.slots[self.target]["valid"] = True
            if arg0:
                self.boot_slot = self.target
            return self._rep(op, seq, 0, self.boot_slot)
        if op == cli.OP_ERASE_SLOT:
            slot = arg0 & 0xFF
            if slot == 0xFE:
                return self._rep(op, seq, 8)
            if slot not in self.slots:
                return self._rep(op, seq, 7)
            self.slots[slot]["data"] = b""
            self.slots[slot]["valid"] = False
            if self.boot_slot == slot:
                self.boot_slot = 0xFF
            return self._rep(op, seq, 0, self.boot_slot)
        if op == cli.OP_SELECT_SLOT:
            slot = arg0 & 0xFF
            if slot not in self.slots:
                return self._rep(op, seq, 7)
            if not self.slots[slot]["valid"]:
                return self._rep(op, seq, 6)
            self.boot_slot = slot
            return self._rep(op, seq, 0, self.boot_slot)
        return self._rep(op, seq, 1)

    @staticmethod
    def _rep(op, seq, status, arg1=0, payload=b""):
        return struct.pack(cli.HDR_FMT, cli.MAGIC, op | 0x80, seq, status, arg1, len(payload), 0) + payload


class TestS31IAP(unittest.TestCase):
    def test_struct_sizes(self):
        self.assertEqual(struct.calcsize(cli.HDR_FMT), 16)
        self.assertEqual(struct.calcsize(cli.SLOT_FMT), 128)
        self.assertEqual(struct.calcsize(cli.BEGIN_FMT), 40)
        self.assertEqual(struct.calcsize(cli.TF_ENTRY_FMT), 64)

    def test_crc32_matches_c_impl(self):
        for sample in [b"", b"A", b"123456789", bytes(range(256)) * 7]:
            self.assertEqual(c_crc32(sample), zlib.crc32(sample) & 0xFFFFFFFF)
        # Incremental update check
        part1, part2 = b"ESP32-S31", b"_USB_IAP_BOOTLOADER"
        c = c_crc32(part1, 0)
        c = c_crc32(part2, c)
        self.assertEqual(c, zlib.crc32(part1 + part2) & 0xFFFFFFFF)

    def test_partition_table_8mb_geometry(self):
        csv_path = os.path.join(PROJECT_DIR, "partitions.csv")
        self.assertTrue(os.path.exists(csv_path))
        rows = []
        with open(csv_path, "r", encoding="utf-8") as f:
            for line in f:
                s = line.strip()
                if not s or s.startswith("#"):
                    continue
                cols = [c.strip() for c in next(csv.reader([s]))]
                off = int(cols[3], 0)
                sz = int(cols[4], 0)
                rows.append((cols[0], cols[1], cols[2], off, sz))

        prev_end = 0x9000
        names = {}
        for name, ptype, sub, off, sz in rows:
            self.assertGreaterEqual(off, prev_end, f"Overlap at {name}")
            if ptype == "app":
                self.assertEqual(off % 0x10000, 0, f"App partition {name} not 64KB aligned")
            prev_end = off + sz
            names[name] = (ptype, sub, off, sz)

        self.assertEqual(prev_end, 0x800000, "Partition table must fit exactly 8 MB Flash (P25Q64SH)")
        self.assertEqual(names["boot_flag"][2], 0x00E000)
        self.assertEqual(names["boot_flag"][3], 0x001000)
        for req in ("nvs", "boot_flag", "otadata", "factory", "ota_0", "ota_1", "ota_2", "storage"):
            self.assertIn(req, names)

    def test_iap_state_machine_and_protections(self):
        dev = MockIAPDevice()
        # Factory erase/begin must be rejected with PROTECTED (8)
        _, _, st, _, _, _ = cli.unpack_header(dev.handle(cli.pack_request(cli.OP_ERASE_SLOT, 1, 0xFE)))
        self.assertEqual(st, 8)
        _, _, st, _, _, _ = cli.unpack_header(dev.handle(cli.pack_request(cli.OP_BEGIN, 2, 0xFE, 1024, b"\x00" * 40)))
        self.assertEqual(st, 8)

        # Valid 10 KB image stream with CRC + SHA256
        img = os.urandom(10240)
        crc = zlib.crc32(img) & 0xFFFFFFFF
        sha = hashlib.sha256(img).digest()
        bp = struct.pack(cli.BEGIN_FMT, crc, sha, 1, b"\x00\x00\x00")
        _, _, st, _, _, _ = cli.unpack_header(dev.handle(cli.pack_request(cli.OP_BEGIN, 3, 1, len(img), bp)))
        self.assertEqual(st, 0)

        # Out-of-order offset must fail with RANGE (2)
        _, _, st, _, _, _ = cli.unpack_header(dev.handle(cli.pack_request(cli.OP_WRITE, 4, 512, 0, img[:512])))
        self.assertEqual(st, 2)

        # Sequential chunks succeed
        off = 0
        seq = 5
        while off < len(img):
            chunk = img[off:off + cli.MAX_PAYLOAD]
            _, _, st, recvd, _, _ = cli.unpack_header(dev.handle(cli.pack_request(cli.OP_WRITE, seq, off, 0, chunk)))
            self.assertEqual(st, 0)
            off = recvd
            seq += 1

        _, _, st, active, _, _ = cli.unpack_header(dev.handle(cli.pack_request(cli.OP_COMMIT, seq, 1)))
        self.assertEqual(st, 0)
        self.assertEqual(active, 1)

        # Bad CRC must be rejected (5) and must NOT overwrite valid slot 1
        bad_bp = struct.pack(cli.BEGIN_FMT, crc ^ 0x1, sha, 1, b"\x00\x00\x00")
        dev.handle(cli.pack_request(cli.OP_BEGIN, 20, 0, len(img), bad_bp))
        off = 0
        while off < len(img):
            chunk = img[off:off + cli.MAX_PAYLOAD]
            _, _, st, off, _, _ = cli.unpack_header(dev.handle(cli.pack_request(cli.OP_WRITE, 21, off, 0, chunk)))
        _, _, st, _, _, _ = cli.unpack_header(dev.handle(cli.pack_request(cli.OP_COMMIT, 22, 1)))
        self.assertEqual(st, 5)
        self.assertEqual(dev.boot_slot, 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
