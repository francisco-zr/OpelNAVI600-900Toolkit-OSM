#!/usr/bin/env python3
"""
CPRNAV_2 codec for Bosch navigation map files (Opel Navi 600/900 SD cards).

Many files under cryptnav/ on the map SD card are stored in Bosch's
"CPRNAV_2" container: a small header, a table of block offsets, and blocks
that each unpack to one fixed-size chunk. The firmware's reader is the DAPI
component in ProcNav.elf (components/dapi/devicemanager/devicehandler/
compression/cpr_*.cpp); in firmware v2.08 the "CPRNAV_2" signature is at VA
0x00bb96d8 and the four LZ code tables are built at 0x0011bc10-0x0011c4e8.

This is an independent implementation, written from the format description
published with sapphire-bt/lcn2kai-decompress (Nissan Connect 3 SD cards use
the same Bosch DAPI component). It also includes a compressor, so that files
can be rebuilt and round-trip tested.

Container (all little-endian):

  0x00  u16       version, must be 5
  0x02  u16       block size in KiB (1..64)
  0x04  char[8]   "CPRNAV_2"
  0x0C  u32       unpacked size in bytes
  0x10  u8        mode: 3 = compressed, 1 = stored
  0x11  u8        unknown (0 in every file seen)
  0x12  u16       unknown, not read by the firmware (1 in every file seen)
  0x14  u32[n+1]  offsets of blocks 0..n-1, then the end of the data,
                  where n = ceil(unpacked size / block size)

Block (starts 4-byte aligned; unpacks to one block-size chunk):

  +0    literal-area offset, from the block start   (u16; u32 if 64 KiB blocks)
  +2    number of zero bytes that fill the chunk after the decoded data
        (u16; u32 if 64 KiB blocks)
  ...   bitstream, read LSB-first 32 bits at a time: a 2-bit code-table index,
        then tokens until the chunk is full
  ...   literal bytes

Token codes (prefix code value, LSB-first, then length bits, then distance
bits). All four tables share the prefix codes; they differ in distance
alignment, window size and long-token length bits:

  code   bits  command
  0      2     copy 1 literal
  1      2     match, length 2-5,  near distance
  3      3     match, length 2-5,  middle distance
  2      3     match, length 2-5,  far distance
  6      3     copy 2-9 literals
  7      4     match, long length, near distance
  15     5     match, long length, middle distance
  31     6     match, long length, far distance
  63     6     copy 10+ literals

Usage:
  cprnav.py info FILE...
  cprnav.py verify PATH...                 decode everything, write nothing
  cprnav.py decompress IN OUT
  cprnav.py decompress -o OUTDIR PATH...   directories are searched recursively
  cprnav.py compress IN OUT [--table N] [--block-kib K] [--stored]
"""

from __future__ import annotations

import argparse
import os
import struct
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import BinaryIO, Iterator

SIGNATURE = b"CPRNAV_2"
VERSION = 5
HEADER = struct.Struct("<HH8sIBBH")  # 20 bytes
MODE_STORED = 1
MODE_COMPRESSED = 3

LITERAL, LITERALS, MATCH = 1, 2, 3


class CprError(ValueError):
    """The data is not a valid CPRNAV_2 stream."""


# ─── Code tables ────────────────────────────────────────────────────────────


@dataclass(frozen=True)
class Entry:
    cmd: int
    code: int        # prefix code value, LSB-first
    code_bits: int
    len_bits: int
    len_base: int
    dist_bits: int = 0
    dist_base: int = 0


@dataclass(frozen=True)
class CodeTable:
    align: int        # match distances are multiples of this (2 or 4)
    max_dist: int     # largest distance the firmware's table declares
    entries: tuple
    lookup: tuple = field(repr=False)  # 64 entries, indexed by the next 6 bits

    @property
    def shift(self) -> int:
        return self.align >> 1


def _make_table(align: int, near: tuple, mid: tuple, far: tuple,
                match_len_bits: int, lit_len_bits: int, max_dist: int) -> CodeTable:
    """near/mid/far are (dist_bits, dist_base)."""
    entries = (
        Entry(LITERAL, 0b0, 2, 0, 1),
        Entry(MATCH, 0b1, 2, 2, 2, *near),
        Entry(MATCH, 0b011, 3, 2, 2, *mid),
        Entry(MATCH, 0b010, 3, 2, 2, *far),
        Entry(LITERALS, 0b110, 3, 3, 2),
        Entry(MATCH, 0b0111, 4, match_len_bits, 6, *near),
        Entry(MATCH, 0b01111, 5, match_len_bits, 6, *mid),
        Entry(MATCH, 0b011111, 6, match_len_bits, 6, *far),
        Entry(LITERALS, 0b111111, 6, lit_len_bits, 10),
    )
    lookup: list = [None] * 64
    for e in entries:
        for i in range(e.code, 64, 1 << e.code_bits):
            if lookup[i] is not None:
                raise AssertionError("prefix codes are not prefix-free")
            lookup[i] = e
    if any(x is None for x in lookup):
        raise AssertionError("prefix codes do not cover every bit pattern")
    return CodeTable(align, max_dist, entries, tuple(lookup))


# cpr_tclCodeTable::vSetStandardTable(0..3)
TABLES = (
    _make_table(2, (4, 2), (8, 34), (11, 546), 5, 8, 4640),
    _make_table(4, (3, 4), (7, 36), (10, 548), 5, 8, 4640),
    _make_table(4, (4, 4), (8, 68), (11, 1092), 4, 7, 9184),
    _make_table(2, (4, 2), (8, 34), (10, 546), 5, 8, 2592),
)

# Flattened per-table lookup used by the decoder's hot loop:
# (cmd, code_bits, len_bits, len_base, dist_bits, dist_base)
_FAST = tuple(
    tuple((e.cmd, e.code_bits, e.len_bits, e.len_base, e.dist_bits, e.dist_base)
          for e in t.lookup)
    for t in TABLES
)


# ─── Header ─────────────────────────────────────────────────────────────────


@dataclass
class FileHeader:
    version: int
    block_kib: int
    unpacked_size: int
    mode: int
    unknown_11: int
    unknown_12: int
    offsets: list  # n + 1 entries

    @property
    def block_size(self) -> int:
        return self.block_kib << 10

    @property
    def num_blocks(self) -> int:
        return len(self.offsets) - 1

    @property
    def data_end(self) -> int:
        return self.offsets[-1]


def is_cprnav(head: bytes) -> bool:
    return head[4:12] == SIGNATURE


def parse_header(data: bytes) -> FileHeader:
    """Parse the header and block table. `data` must hold at least the table."""
    if len(data) < HEADER.size or not is_cprnav(data):
        raise CprError("not a CPRNAV_2 file")
    version, kib, _, size, mode, u11, u12 = HEADER.unpack_from(data)
    if version != VERSION:
        raise CprError(f"unsupported version {version}")
    if not 0 < kib <= 64:
        raise CprError(f"unsupported block size {kib} KiB")
    n = -(-size // (kib << 10))
    need = HEADER.size + 4 * (n + 1)
    if len(data) < need:
        raise CprError(f"truncated block table ({len(data)} < {need} bytes)")
    offsets = list(struct.unpack_from(f"<{n + 1}I", data, HEADER.size))
    return FileHeader(version, kib, size, mode, u11, u12, offsets)


def read_header(f: BinaryIO) -> FileHeader:
    """Read just the header and block table from an open file."""
    f.seek(0)
    head = f.read(HEADER.size)
    if len(head) < HEADER.size or not is_cprnav(head):
        raise CprError("not a CPRNAV_2 file")
    kib = struct.unpack_from("<H", head, 2)[0]
    size = struct.unpack_from("<I", head, 0x0C)[0]
    if not 0 < kib <= 64:
        raise CprError(f"unsupported block size {kib} KiB")
    n = -(-size // (kib << 10))
    return parse_header(head + f.read(4 * (n + 1)))


def header_problems(h: FileHeader, file_size: int) -> list:
    """Structural problems that would make the firmware reject or misread the file."""
    problems = []
    if h.mode not in (MODE_STORED, MODE_COMPRESSED):
        problems.append(f"unknown mode {h.mode}")
    table_end = HEADER.size + 4 * len(h.offsets)
    prev = table_end
    for i, off in enumerate(h.offsets):
        if i < h.num_blocks and off & 3:
            problems.append(f"block {i} offset 0x{off:x} not 4-byte aligned")
            break
        if off < prev:
            problems.append(f"block {i} offset 0x{off:x} goes backwards")
            break
        prev = off
    if h.data_end > file_size:
        problems.append(f"data end 0x{h.data_end:x} beyond file size 0x{file_size:x}")
    return problems


# ─── Decoder ────────────────────────────────────────────────────────────────


def decode_block(data: bytes, start: int, block_size: int, mode: int,
                 remaining: int) -> bytes:
    """Unpack the block at data[start] into at most `block_size` bytes.

    `remaining` is how much of the file is still to be unpacked. Only in the
    final block (remaining <= decoded length) may a token run past the end;
    it is cut short there, as the firmware does. Elsewhere it is an error.
    The caller appends the zero fill.
    """
    if start & 3:
        raise CprError(f"block at 0x{start:x} is not 4-byte aligned")
    wide = block_size >= 0x10000
    hdr = 8 if wide else 4
    if start + hdr > len(data):
        raise CprError(f"block at 0x{start:x} is truncated")
    lit_off, zero = struct.unpack_from("<II" if wide else "<HH", data, start)
    end = block_size - zero
    if end < 0:
        raise CprError(f"block at 0x{start:x}: zero fill {zero} exceeds block size")
    last = remaining <= end
    end = min(end, remaining)
    pos = start + hdr

    if mode == MODE_STORED:
        out = data[pos:pos + end]
        if len(out) != end:
            raise CprError(f"stored block at 0x{start:x} is truncated")
        return bytes(out)
    if mode != MODE_COMPRESSED:
        raise CprError(f"unknown mode {mode}")

    n = len(data)
    lp = start + lit_off
    buf = int.from_bytes(data[pos:pos + 4], "little")
    pos += 4
    cnt = 30
    lookup = _FAST[buf & 3]
    shift = TABLES[buf & 3].shift
    buf >>= 2
    out = bytearray()
    olen = 0

    while olen < end:
        if cnt < 25:  # longest token: 6 code + 8 length or 6 + 5 + 11 bits
            buf |= int.from_bytes(data[pos:pos + 4], "little") << cnt
            pos += 4
            cnt += 32
        cmd, cbits, lbits, lbase, dbits, dbase = lookup[buf & 63]
        buf >>= cbits
        cnt -= cbits

        if cmd == LITERAL:
            if lp >= n:
                raise CprError(f"block at 0x{start:x}: literal area runs past end of file")
            out.append(data[lp])
            lp += 1
            olen += 1
            continue

        length = lbase + (buf & ((1 << lbits) - 1))
        buf >>= lbits
        cnt -= lbits
        if olen + length > end:
            if not last:
                raise CprError(f"block at 0x{start:x}: token of {length} bytes overruns the block")
            length = end - olen

        if cmd == LITERALS:
            if lp + length > n:
                raise CprError(f"block at 0x{start:x}: literal area runs past end of file")
            out += data[lp:lp + length]
            lp += length
        else:
            dist = dbase + ((buf & ((1 << dbits) - 1)) << shift)
            buf >>= dbits
            cnt -= dbits
            src = olen - dist
            if src < 0:
                raise CprError(f"block at 0x{start:x}: match distance {dist} reaches before the block")
            if dist >= length:
                out += out[src:src + length]
            else:
                # Overlapping copy: repeat the last `dist` bytes.
                piece = out[src:olen]
                out += (piece * (length // dist + 1))[:length]
        olen += length

    if pos - cnt // 8 > n + 4:
        raise CprError(f"block at 0x{start:x}: bitstream runs past end of file")
    return bytes(out)


def iter_decompress(data: bytes, header: FileHeader | None = None) -> Iterator[bytes]:
    """Yield the unpacked file one block-size chunk at a time."""
    h = header or parse_header(data)
    problems = header_problems(h, len(data))
    if problems:
        raise CprError("; ".join(problems))
    done = 0
    for i in range(h.num_blocks):
        remaining = h.unpacked_size - done
        chunk = decode_block(data, h.offsets[i], h.block_size, h.mode, remaining)
        full = min(h.block_size, remaining)
        if len(chunk) < full:
            chunk += bytes(full - len(chunk))
        done += full
        yield chunk


def decompress(data: bytes) -> bytes:
    return b"".join(iter_decompress(data))


# ─── Encoder ────────────────────────────────────────────────────────────────


class _BitWriter:
    def __init__(self) -> None:
        self.acc = 0
        self.n = 0

    def put(self, value: int, bits: int) -> None:
        if value >> bits:
            raise AssertionError(f"{value} does not fit in {bits} bits")
        self.acc |= value << self.n
        self.n += bits

    def to_bytes(self) -> bytes:
        words = (self.n + 31) // 32
        return self.acc.to_bytes(words * 4, "little")


def _encode_tokens(body: bytes, table_idx: int) -> tuple[bytes, bytes]:
    """Greedy LZ77 parse of `body`. Returns (bitstream, literal bytes)."""
    t = TABLES[table_idx]
    e = t.entries
    lit1, short_m, lit_short, long_m, lit_long = e[0], e[1:4], e[4], e[5:8], e[8]
    max_len = long_m[0].len_base + (1 << long_m[0].len_bits) - 1
    max_lit = lit_long.len_base + (1 << lit_long.len_bits) - 1
    # Distance classes: (dist_bits, dist_base, highest encodable distance)
    classes = [(m.dist_bits, m.dist_base,
                min(m.dist_base + (((1 << m.dist_bits) - 1) << t.shift), t.max_dist))
               for m in short_m]
    min_dist = classes[0][1]
    max_dist = classes[2][2]

    bw = _BitWriter()
    bw.put(table_idx, 2)
    lits = bytearray()

    def emit_literals(a: int, b: int) -> None:
        while a < b:
            k = b - a
            if k == 1:
                bw.put(lit1.code, lit1.code_bits)
                m = 1
            elif k <= 9:
                bw.put(lit_short.code, lit_short.code_bits)
                bw.put(k - lit_short.len_base, lit_short.len_bits)
                m = k
            else:
                m = min(k, max_lit)
                bw.put(lit_long.code, lit_long.code_bits)
                bw.put(m - lit_long.len_base, lit_long.len_bits)
            lits.extend(body[a:a + m])
            a += m

    def emit_match(length: int, dist: int) -> None:
        for ci, (dbits, dbase, dmax) in enumerate(classes):
            if dist <= dmax:
                break
        else:
            raise AssertionError(f"distance {dist} not encodable")
        ent = short_m[ci] if length <= 5 else long_m[ci]
        bw.put(ent.code, ent.code_bits)
        bw.put(length - ent.len_base, ent.len_bits)
        bw.put((dist - dbase) >> t.shift, dbits)

    n = len(body)
    heads: dict = {}
    i = pending = 0

    def insert(p: int) -> None:
        if p + 3 <= n:
            lst = heads.setdefault(body[p:p + 3], [])
            lst.append(p)
            if len(lst) > 64:
                del lst[:32]

    while i < n:
        best_len = best_dist = 0
        if i + 3 <= n:
            cands = heads.get(body[i:i + 3])
            if cands:
                lim = min(max_len, n - i)
                for j in reversed(cands[-32:]):
                    d = i - j
                    if d > max_dist:
                        break
                    if d < min_dist or d % t.align or d < 3:
                        continue
                    # The firmware copies a match in one move, not byte by byte,
                    # so a match may not overlap its own output: length <= d.
                    dlim = min(lim, d)
                    length = 3
                    while length < dlim and body[j + length] == body[i + length]:
                        length += 1
                    if length > best_len:
                        best_len, best_dist = length, d
                        if length == lim:
                            break
        if best_len >= 3:
            emit_literals(pending, i)
            emit_match(best_len, best_dist)
            for p in range(i, i + best_len):
                insert(p)
            i += best_len
            pending = i
        else:
            insert(i)
            i += 1
    emit_literals(pending, n)
    return bw.to_bytes(), bytes(lits)


def encode_block(chunk: bytes, block_size: int, mode: int = MODE_COMPRESSED,
                 table: int = 0) -> bytes:
    """Encode one chunk (at most block_size bytes) as a 4-byte-aligned block."""
    if len(chunk) > block_size:
        raise ValueError("chunk larger than block size")
    body = chunk.rstrip(b"\0")  # trailing zeros come back as zero fill
    zero = block_size - len(body)
    wide = block_size >= 0x10000
    hdr = 8 if wide else 4
    if mode == MODE_STORED:
        stream, lits = b"", body
    elif mode == MODE_COMPRESSED:
        stream, lits = _encode_tokens(body, table)
    else:
        raise ValueError(f"unknown mode {mode}")
    lit_off = hdr + len(stream)
    if not wide and lit_off > 0xFFFF:
        raise ValueError("bitstream too long for a 16-bit literal offset")
    blk = struct.pack("<II" if wide else "<HH", lit_off, zero) + stream + lits
    return blk + bytes(-len(blk) & 3)


def compress(data: bytes, block_kib: int = 16, mode: int = MODE_COMPRESSED,
             table: int = 0) -> bytes:
    if not 0 < block_kib <= 64:
        raise ValueError("block size must be 1..64 KiB")
    if table not in range(4):
        raise ValueError("table must be 0..3")
    bs = block_kib << 10
    n = -(-len(data) // bs)
    blocks = [encode_block(data[k * bs:(k + 1) * bs], bs, mode, table) for k in range(n)]
    pos = HEADER.size + 4 * (n + 1)
    offsets = []
    for b in blocks:
        offsets.append(pos)
        pos += len(b)
    offsets.append(pos)
    head = HEADER.pack(VERSION, block_kib, SIGNATURE, len(data), mode, 0, 1)
    return head + struct.pack(f"<{n + 1}I", *offsets) + b"".join(blocks)


# ─── CLI ────────────────────────────────────────────────────────────────────


def _walk(paths: list) -> Iterator[tuple]:
    """(file, path relative to the argument it came from)"""
    for p in paths:
        if p.is_dir():
            for dirpath, dirnames, filenames in os.walk(p):
                dirnames.sort()
                for name in sorted(filenames):
                    f = Path(dirpath) / name
                    yield f, f.relative_to(p)
        elif p.is_file():
            yield p, Path(p.name)
        else:
            print(f"not found: {p}", file=sys.stderr)


def _file_is_cprnav(path: Path) -> bool:
    with path.open("rb") as f:
        return is_cprnav(f.read(12))


def _inside(child: Path, parent: Path) -> bool:
    child, parent = child.resolve(), parent.resolve()
    return child == parent or parent in child.parents


def cmd_info(args) -> int:
    rc = 0
    for f, _ in _walk(args.paths):
        if not _file_is_cprnav(f):
            if not args.quiet:
                print(f"{f}: not CPRNAV_2")
            continue
        size = f.stat().st_size
        with f.open("rb") as fh:
            try:
                h = read_header(fh)
            except CprError as e:
                print(f"{f}: {e}")
                rc = 1
                continue
        mode = {1: "stored", 3: "compressed"}.get(h.mode, f"mode {h.mode}")
        ratio = size / h.unpacked_size if h.unpacked_size else 0
        print(f"{f}: v{h.version} {h.block_kib} KiB blocks x{h.num_blocks}, {mode}, "
              f"{size:,} -> {h.unpacked_size:,} bytes ({ratio:.0%}), "
              f"unk11={h.unknown_11} unk12={h.unknown_12}")
        for p in header_problems(h, size):
            print(f"    PROBLEM: {p}")
            rc = 1
    return rc


def cmd_verify(args) -> int:
    ok = bad = skipped = 0
    packed = unpacked = 0
    t0 = time.monotonic()
    for f, _ in _walk(args.paths):
        if not _file_is_cprnav(f):
            skipped += 1
            continue
        data = f.read_bytes()
        try:
            h = parse_header(data)
            out = decompress(data)
            if len(out) != h.unpacked_size:
                raise CprError(f"unpacked {len(out)} bytes, header says {h.unpacked_size}")
        except CprError as e:
            print(f"FAIL {f}: {e}")
            bad += 1
            continue
        ok += 1
        packed += len(data)
        unpacked += len(out)
        if args.verbose:
            print(f"ok   {f} ({len(data):,} -> {len(out):,})")
    dt = time.monotonic() - t0
    print(f"{ok} ok, {bad} failed, {skipped} not CPRNAV_2; "
          f"{packed:,} -> {unpacked:,} bytes in {dt:.1f} s")
    return 1 if bad else 0


def cmd_decompress(args) -> int:
    if args.out_dir is None:
        if len(args.paths) != 2:
            raise SystemExit("usage: decompress IN OUT  or  decompress -o OUTDIR PATH...")
        src, dst = args.paths
        if dst.exists() and dst.resolve() == src.resolve():
            raise SystemExit("refusing to overwrite the input")
        out = decompress(src.read_bytes())
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(out)
        print(f"{src} -> {dst} ({len(out):,} bytes)", file=sys.stderr)
        return 0

    for p in args.paths:
        if p.is_dir() and _inside(args.out_dir, p):
            raise SystemExit(f"output directory is inside the input {p}; refusing")
    rc = 0
    for f, rel in _walk(args.paths):
        if not _file_is_cprnav(f):
            continue
        dst = args.out_dir / rel
        try:
            out = decompress(f.read_bytes())
        except CprError as e:
            print(f"FAIL {f}: {e}", file=sys.stderr)
            rc = 1
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(out)
        print(f"{f} -> {dst} ({len(out):,} bytes)", file=sys.stderr)
    return rc


def cmd_compress(args) -> int:
    data = args.input.read_bytes()
    mode = MODE_STORED if args.stored else MODE_COMPRESSED
    packed = compress(data, args.block_kib, mode, args.table)
    if decompress(packed) != data:
        raise SystemExit("round-trip check failed; nothing written")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(packed)
    print(f"{args.input} -> {args.output} ({len(data):,} -> {len(packed):,} bytes, "
          f"table {args.table}, {args.block_kib} KiB blocks, round trip ok)")
    return 0


def main(argv: list | None = None) -> int:
    ap = argparse.ArgumentParser(description="CPRNAV_2 codec (Bosch navigation map files)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("info", help="show container headers")
    p.add_argument("paths", nargs="+", type=Path)
    p.add_argument("-q", "--quiet", action="store_true", help="hide non-CPRNAV files")

    p = sub.add_parser("verify", help="decode every CPRNAV_2 file; write nothing")
    p.add_argument("paths", nargs="+", type=Path)
    p.add_argument("-v", "--verbose", action="store_true")

    p = sub.add_parser("decompress", help="unpack files")
    p.add_argument("paths", nargs="+", type=Path)
    p.add_argument("-o", "--out-dir", type=Path, default=None,
                   help="mirror the input tree here (unpacks CPRNAV_2 files only)")

    p = sub.add_parser("compress", help="pack a file")
    p.add_argument("input", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--table", type=int, default=0, choices=range(4))
    p.add_argument("--block-kib", type=int, default=16)
    p.add_argument("--stored", action="store_true", help="store blocks uncompressed (mode 1)")

    args = ap.parse_args(argv)
    return {"info": cmd_info, "verify": cmd_verify, "decompress": cmd_decompress,
            "compress": cmd_compress}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
