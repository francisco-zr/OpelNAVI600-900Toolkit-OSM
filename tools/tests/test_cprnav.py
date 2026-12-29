"""Tests for tools/cprnav.py.  Run: python3 -m unittest discover tools/tests"""

from __future__ import annotations

import random
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import cprnav  # noqa: E402
from cprnav import CprError, HEADER, MODE_COMPRESSED, MODE_STORED  # noqa: E402

BS = 16 * 1024


def container(size: int, blocks: list, mode: int = MODE_COMPRESSED, kib: int = 16) -> bytes:
    """Wrap hand-made blocks in a CPRNAV_2 header."""
    pos = HEADER.size + 4 * (len(blocks) + 1)
    offs = []
    for b in blocks:
        offs.append(pos)
        pos += len(b)
    offs.append(pos)
    return (HEADER.pack(5, kib, b"CPRNAV_2", size, mode, 0, 1)
            + struct.pack(f"<{len(offs)}I", *offs) + b"".join(blocks))


# Built by hand from the format description, independent of the encoder.
# Table 0. Tokens, LSB-first:
#   table index 0               bits 0-1   = 00
#   LITERALS code 6 (3 bits)    bits 2-4   = 0,1,1   length 2+0 (3 bits) = 000
#   MATCH near code 1 (2 bits)  bits 8-9   = 1,0     length 2+2 (2 bits): bit 11
#                               distance 2+(0<<1) (4 bits) = 0000
#   LITERAL code 0 (2 bits)     bits 16-17 = 00
# word = bit3 + bit4 + bit8 + bit11 = 0x918.  Output "AB" + "ABAB" + "C".
HAND_BLOCK = (struct.pack("<HH", 8, BS - 7)     # literals at +8, 16377 zero bytes
              + struct.pack("<I", 0x918) + b"ABC\0")


class HandMadeVectors(unittest.TestCase):
    def test_hand_block(self):
        data = container(7, [HAND_BLOCK])
        self.assertEqual(data[0x14:0x1C], struct.pack("<II", 28, 40))
        self.assertEqual(cprnav.decompress(data), b"ABABABC")

    def test_zero_fill(self):
        # Same tokens, but the file is 20 bytes: 7 decoded + 13 zero fill.
        blk = struct.pack("<HH", 8, BS - 7) + struct.pack("<I", 0x918) + b"ABC\0"
        self.assertEqual(cprnav.decompress(container(20, [blk])), b"ABABABC" + bytes(13))

    def test_last_block_truncates_token(self):
        # "AB", then a match of length 4 in a 3-byte file: cut to "A".
        # LITERALS: bits 2-4 = 0,1,1; length 000.  MATCH code 1 at bit 8,
        # length 2 at bits 10-11 (bit 11), distance 0.
        blk = struct.pack("<HH", 8, BS - 3) + struct.pack("<I", 0x918) + b"AB\0\0"
        self.assertEqual(cprnav.decompress(container(3, [blk])), b"ABA")

    def test_overrun_in_inner_block_is_error(self):
        blk = struct.pack("<HH", 8, BS - 3) + struct.pack("<I", 0x918) + b"AB\0\0"
        with self.assertRaises(CprError):
            cprnav.decode_block(blk, 0, BS, MODE_COMPRESSED, remaining=100)

    def test_stored_block(self):
        blk = struct.pack("<HH", 4, BS - 5) + b"hello\0\0\0"
        self.assertEqual(cprnav.decompress(container(5, [blk], MODE_STORED)), b"hello")

    def test_wide_header_for_64k_blocks(self):
        blk = struct.pack("<II", 8, 0x10000 - 5) + b"hello\0\0\0"
        self.assertEqual(cprnav.decompress(container(5, [blk], MODE_STORED, kib=64)), b"hello")


class Errors(unittest.TestCase):
    def test_bad_signature(self):
        with self.assertRaises(CprError):
            cprnav.parse_header(b"\x05\x00\x10\x00NOTCPRNV" + bytes(16))

    def test_bad_version(self):
        data = bytearray(container(7, [HAND_BLOCK]))
        data[0] = 4
        with self.assertRaises(CprError):
            cprnav.decompress(bytes(data))

    def test_unaligned_block(self):
        data = bytearray(container(7, [HAND_BLOCK]))
        struct.pack_into("<I", data, 0x14, 29)
        with self.assertRaises(CprError):
            cprnav.decompress(bytes(data))

    def test_distance_before_block(self):
        # MATCH as the very first token: nothing to copy from.
        blk = struct.pack("<HH", 8, BS - 4) + struct.pack("<I", 0b0100_0001_00) + b""
        with self.assertRaises(CprError):
            cprnav.decompress(container(4, [blk]))

    def test_truncated_file(self):
        data = container(7, [HAND_BLOCK])
        with self.assertRaises(CprError):
            cprnav.decompress(data[:-6])

    def test_problems_reported(self):
        data = bytearray(container(7, [HAND_BLOCK]))
        data[0x10] = 9
        h = cprnav.parse_header(bytes(data))
        self.assertIn("unknown mode 9", cprnav.header_problems(h, len(data)))


def sample_data(rng: random.Random, n: int) -> bytes:
    """Map-like data: records with repeats, runs, zero padding and noise."""
    out = bytearray()
    words = [rng.randbytes(rng.randint(2, 12)) for _ in range(40)]
    while len(out) < n:
        r = rng.random()
        if r < 0.4:
            out += rng.choice(words)
        elif r < 0.55:
            out += bytes([rng.randrange(256)]) * rng.randint(1, 80)
        elif r < 0.65 and len(out) > 8:
            d = rng.randint(1, min(len(out), 9000))
            for _ in range(rng.randint(2, 60)):
                out.append(out[-d])
        elif r < 0.7:
            out += bytes(rng.randint(1, 300))
        else:
            out += rng.randbytes(rng.randint(1, 40))
    return bytes(out[:n])


class RoundTrip(unittest.TestCase):
    def check(self, data: bytes, **kw):
        packed = cprnav.compress(data, **kw)
        h = cprnav.parse_header(packed)
        self.assertEqual(cprnav.header_problems(h, len(packed)), [])
        self.assertEqual(cprnav.decompress(packed), data)
        return packed

    def test_sizes(self):
        rng = random.Random(1)
        for n in (0, 1, 2, 3, 100, BS - 1, BS, BS + 1, 3 * BS + 777):
            with self.subTest(n=n):
                self.check(sample_data(rng, n))

    def test_all_tables(self):
        rng = random.Random(2)
        data = sample_data(rng, 2 * BS + 123)
        for t in range(4):
            with self.subTest(table=t):
                packed = self.check(data, table=t)
                self.assertLess(len(packed), len(data))

    def test_block_sizes(self):
        rng = random.Random(3)
        data = sample_data(rng, 150_000)
        for kib in (1, 4, 16, 32, 63, 64):
            with self.subTest(kib=kib):
                self.check(data, block_kib=kib)

    def test_stored(self):
        rng = random.Random(4)
        self.check(sample_data(rng, 40_000), mode=MODE_STORED)

    def test_zeros_and_runs(self):
        self.check(bytes(3 * BS))
        self.check(b"\x00" * 100 + b"x")
        self.check(b"a" * 50_000)
        self.check(b"ab" * 30_000 + bytes(5000))

    def test_incompressible(self):
        rng = random.Random(5)
        self.check(rng.randbytes(50_000))

    def test_no_overlapping_matches(self):
        # The firmware copies a match in one move: a match longer than its
        # distance would read bytes not yet written. The encoder must not make one.
        data = b"\x00\x01" * 2000 + b"abcabcabc" * 300 + bytes(1000) + b"x"
        packed = self.check(data, table=0)
        h = cprnav.parse_header(packed)
        start = h.offsets[0]
        lit_off, _ = struct.unpack_from("<HH", packed, start)
        pos = start + 4
        buf = int.from_bytes(packed[pos:pos + 4], "little"); pos += 4; cnt = 30
        lookup = cprnav._FAST[buf & 3]; shift = cprnav.TABLES[buf & 3].shift; buf >>= 2
        olen, end = 0, len(data.rstrip(b"\0"))
        while olen < min(end, BS):
            if cnt < 25:
                buf |= int.from_bytes(packed[pos:pos + 4], "little") << cnt; pos += 4; cnt += 32
            cmd, cbits, lbits, lbase, dbits, dbase = lookup[buf & 63]
            buf >>= cbits; cnt -= cbits
            if cmd == cprnav.LITERAL:
                olen += 1
                continue
            length = lbase + (buf & ((1 << lbits) - 1)); buf >>= lbits; cnt -= lbits
            if cmd != cprnav.LITERALS:
                dist = dbase + ((buf & ((1 << dbits) - 1)) << shift); buf >>= dbits; cnt -= dbits
                self.assertLessEqual(length, dist, f"overlapping match at {olen}")
            olen += length


if __name__ == "__main__":
    unittest.main()
