# sd_map_inspect.py — Map SD Card Inspector

Read-only analysis of the files on an Opel Navi 600/900 navigation SD card.
It never writes inside the directory it inspects, and it works on a copy of
the card, never on the card itself.

```bash
python3 tools/sd_map_inspect.py scan ROOT [--verify N|all] [--json REPORT.json]
python3 tools/sd_map_inspect.py compare OLD_ROOT NEW_ROOT [--hash] [--json REPORT.json]
python3 tools/sd_map_inspect.py extract ROOT OUTDIR [--match GLOB] [--copy-plain] [--force]
```

Uses [`cprnav.py`](cprnav_README.md); no third-party packages.

## Before running it: copy the card

Keep the card images and everything derived from them **outside this
repository** (for example `~/OpelNavi-datos/sd/`). They are large,
they are licensed map data, and the card identifiers are tied to your car.

1. **Write-protect the card.** Slide the lock tab down before inserting it,
   and do not open it in the file manager: desktop auto-mounting can write
   to the card.
2. **Find the device.** `lsblk -o NAME,SIZE,RO,TRAN,MODEL`. A built-in reader
   shows up as `mmcblk0`, a USB reader as `sdX`. Check the size matches the
   card. `RO` should be `1` with the tab locked.
3. **Image the whole device** (not the partition) with GNU ddrescue
   (`sudo pacman -S ddrescue`):

   ```bash
   cd ~/OpelNavi-datos/sd
   sudo ddrescue -d -r3 /dev/mmcblk0 sd2016.img sd2016.mapfile
   ```

   For a card that no longer reads well, do a quick pass that skips bad
   areas first, then retry them; the mapfile lets you resume:

   ```bash
   sudo ddrescue -d -n  /dev/sdX sd2019.img sd2019.mapfile
   sudo ddrescue -d -r3 /dev/sdX sd2019.img sd2019.mapfile
   ```

   Never run `fsck` or a "repair" on a failing card before it is imaged.
4. **Check the copy.** Read the card a second time and compare:

   ```bash
   sudo cat /dev/mmcblk0 | sha256sum
   sha256sum sd2016.img
   ```

5. **Card ID (optional).** Only a built-in reader exposes it:
   `cat /sys/block/mmcblk0/device/cid > sd2016.cid`. Keep it with the image.

## Getting the files out of the image (no root needed)

Either attach the image read-only through udisks:

```bash
udisksctl loop-setup -r -f sd2016.img        # prints /dev/loopN
udisksctl mount -b /dev/loopNp1 -o ro        # prints the mount point
# ... inspect ...
udisksctl unmount -b /dev/loopNp1 && udisksctl loop-delete -b /dev/loopN
```

or copy the FAT partition's files with mtools, using the partition's start
sector from `fdisk -l sd2016.img` (offset = sector × 512):

```bash
mkdir sd2016_files
mcopy -s -m -i sd2016.img@@$((8192*512)) ::/ sd2016_files/
```

## scan

Inventory of one card:

- totals, file kinds by content (`cprnav`, `xml`, `text`, `sqlite`, `png`,
  `binary`, …) and by extension, with the average entropy of the first 64 KiB
- sizes per directory (`--depth`, default 3)
- which of the files the v2.08 firmware opens are present (`MEDIUM.CFG`,
  `DATASET.CFG`, `NAV_ROOT.DAT`, `tp_meta.dat`, `POI_MAPPING.DAT`, …)
- file-name families taken from the firmware's name patterns
  (`NAV%05u.DAT`, `LID%05u.dat`, `%c%d%c%d%c%c.IDX`, …)
- CPRNAV_2 block sizes, modes and header problems
- **non-CPRNAV_2 files with entropy ≥ 7.9 bits/byte**: compressed by some
  other method, or encrypted. This is the key question for the map project.
- contents of small text configs (unpacked first if they are CPRNAV_2), and
  the element names of XML files

`--verify N` unpacks up to N CPRNAV_2 files per extension, spread over the
size range; `--verify all` unpacks all of them. For each extension it reports
failures, the kind of the unpacked data and its entropy. Unpacked data that
still looks random would mean a second layer (such as encryption). Exit code
1 if any file fails.

`--json` writes every file's record and the results for later scripts.

## compare

Compares two cards, such as the 2016 and the 2019 maps: files only in one,
files changed (by size, or by content with `--hash`), totals per directory
and extension, files whose kind changed, and a unified diff of small text
configs such as `DATASET.CFG`. Paths are matched case-insensitively.

## extract

Writes unpacked copies of the CPRNAV_2 files to `OUTDIR`, mirroring the tree,
plus `_extract_manifest.json`. `--copy-plain` copies the other files as well,
`--match` limits it to some paths (for example `--match '*.CFG'`), and
existing outputs are kept unless `--force`. It refuses an `OUTDIR` inside the
card tree or the other way round.

## Tested

On two synthetic card trees built with `cprnav.py` (including a deliberately
corrupted container), on the extracted firmware ISO as a non-card tree, and
on a copy of a real Europe 2019 card (23,491 files, 8.1 GB): `scan --verify 3`
takes about 85 s.
