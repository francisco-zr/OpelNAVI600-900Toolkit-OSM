# cprnav.py — CPRNAV_2 Map File Codec

Unpacks and packs the Bosch **CPRNAV_2** container used by files on the
navigation map SD card (`cryptnav/…`). Pure Python, no dependencies.

The firmware's own reader is the DAPI component inside `ProcNav.elf`
(source paths `components/dapi/devicemanager/devicehandler/compression/
cpr_*.cpp`). In firmware v2.08 the `CPRNAV_2` signature is at VA `0x00bb96d8`
and the four LZ code tables are built at `0x0011bc10`–`0x0011c4e8`; their
distance limits (4640, 9184, 2592) and bases (34/36/68, 546/548/1092) appear
there as immediates.

This is an independent implementation, written from the format description
published with [sapphire-bt/lcn2kai-decompress](https://github.com/sapphire-bt/lcn2kai-decompress)
for Nissan Connect 3 cards, which use the same Bosch DAPI component. That
project has no license, so no code was copied from it.

## Commands

```bash
# Header of one file, or of every CPRNAV_2 file under a directory
python3 tools/cprnav.py info FILE_OR_DIR... [-q]

# Decode everything and check sizes; writes nothing. Exit code 1 on failure.
python3 tools/cprnav.py verify FILE_OR_DIR... [-v]

# Unpack one file, or mirror a tree into OUTDIR (CPRNAV_2 files only)
python3 tools/cprnav.py decompress IN OUT
python3 tools/cprnav.py decompress -o OUTDIR FILE_OR_DIR...

# Pack a file (round-trip checked before anything is written)
python3 tools/cprnav.py compress IN OUT [--table 0-3] [--block-kib 16] [--stored]
```

`decompress -o` refuses an output directory inside its input.

## Format

All values little-endian.

| Offset | Type       | Meaning |
|--------|------------|---------|
| `0x00` | u16        | version, must be 5 |
| `0x02` | u16        | block size in KiB (1–64; 16 in every file seen so far) |
| `0x04` | char[8]    | `CPRNAV_2` |
| `0x0C` | u32        | unpacked size |
| `0x10` | u8         | mode: 3 = compressed, 1 = stored |
| `0x11` | u8         | unknown (0) |
| `0x12` | u16        | unknown, not read by the firmware (1) |
| `0x14` | u32[n+1]   | offsets of blocks 0..n-1, then end of data; n = ceil(size / block size) |

Each block starts 4-byte aligned and unpacks to exactly one block-size chunk
(the last one is cut at the unpacked size):

| Offset | Type | Meaning |
|--------|------|---------|
| `+0` | u16 (u32 for 64 KiB blocks) | offset of the literal bytes, from the block start |
| `+2` | u16 (u32 for 64 KiB blocks) | zero bytes appended after the decoded data |
| …    | bitstream | LSB-first, refilled 32 bits at a time: 2-bit table index, then tokens |
| …    | bytes | literals |

Tokens: a prefix code, then length bits, then distance bits.

| Code (bits) | Command | Length | Distance class |
|-------------|---------|--------|----------------|
| 0 (2)  | 1 literal | 1 | |
| 1 (2)  | match | 2–5 | near |
| 3 (3)  | match | 2–5 | middle |
| 2 (3)  | match | 2–5 | far |
| 6 (3)  | literals | 2–9 | |
| 7 (4)  | match | 6+ | near |
| 15 (5) | match | 6+ | middle |
| 31 (6) | match | 6+ | far |
| 63 (6) | literals | 10+ | |

| Table | Align | Near | Middle | Far | Long match | Long literals |
|-------|-------|------|--------|-----|------------|---------------|
| 0 | 2 | 2–32 | 34–544 | 546–4640 | 6–37 | 10–265 |
| 1 | 4 | 4–32 | 36–544 | 548–4640 | 6–37 | 10–265 |
| 2 | 4 | 4–64 | 68–1088 | 1092–9184 | 6–21 | 10–137 |
| 3 | 2 | 2–32 | 34–544 | 546–2592 | 6–37 | 10–265 |

A match copies `length` bytes from `distance` bytes back in the output. This
decoder accepts a match that overlaps itself (repeating the last `distance`
bytes), but the firmware's decoder (`0x11481c` in v2.08) copies a match in one
move: with `length > distance` it reads bytes not yet written and gets them
wrong. Bosch's files never contain such a match.

In the last block of a file a token may run past the end and is cut short;
anywhere else that is an error ("CPR Overwrite" in the firmware).

## Compressor

`compress` makes a greedy LZ77 parse (3-byte hash chains) with no match
longer than its distance (see above), drops trailing zeros of each block into
the zero-fill field, and writes the same header
constants seen in real files (`0x11` = 0, `0x12` = 1). It is meant for
round-trip tests and for rebuilding files. A rebuilt `nav29317.dat` (road
data, 258 blocks of 16 KiB) unpacks byte for byte through the firmware's own
decoder run in the emulator. Its output is about 2% larger than Bosch's.

## Testing

```bash
python3 -m unittest discover -s tools/tests -v
```

- A block built by hand from the format description, independent of the
  encoder, plus zero fill, last-block truncation, stored and 64 KiB blocks.
- Error cases: bad signature, version, alignment, distance, overrun, truncation.
- Round trips through all four tables, block sizes 1–64 KiB, empty, tiny,
  all-zero, run-heavy and incompressible data.

**Real data:** on a copy of the Europe 2019 card (`sd2-GM-Mid-EUR_D_2019 v4`)
all 20,712 CPRNAV_2 headers are valid (16 KiB blocks, mode 3), and sampled
files of every extension unpack to the sizes their headers state. Speed:
about 5–25 MB/s decoding (depends on the file) and 1.2 MB/s encoding in
CPython.
