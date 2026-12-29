#!/usr/bin/env python3
"""
Read-only inspector for Opel Navi 600/900 map SD card contents.

Point it at a copy of the card's files (an extracted image or a read-only
mount; see tools/docs/sd_map_inspect_README.md). It never writes inside the
directory it inspects.

  scan     inventory: sizes, file kinds, CPRNAV_2 headers, entropy, the
           config files the firmware reads, file-name families, and
           optionally a decode test of CPRNAV_2 files
  compare  what changed between two map versions (e.g. 2016 vs 2019)
  extract  write unpacked copies of CPRNAV_2 files to another directory

Usage:
  sd_map_inspect.py scan ROOT [--verify N|all] [--json REPORT.json]
  sd_map_inspect.py compare OLD_ROOT NEW_ROOT [--hash] [--json REPORT.json]
  sd_map_inspect.py extract ROOT OUTDIR [--match GLOB] [--copy-plain] [--force]
"""

from __future__ import annotations

import argparse
import collections
import difflib
import fnmatch
import hashlib
import json
import math
import os
import re
import shutil
import sys
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
import cprnav  # noqa: E402

SAMPLE = 64 * 1024
TEXT_MAX = 256 * 1024          # text files larger than this are not printed
HIGH_ENTROPY = 7.9             # bits per byte; random or encrypted data is ~8.0

# File names the v2.08 firmware opens (strings in ProcNav.elf / sysprogosalio.elf).
KNOWN_FILES = [
    "MEDIUM.CFG", "DATASET.CFG", "VERSION.TXT", "NAV_ROOT.DAT", "ROOT.DAT",
    "TP_META.DAT", "POI_MAPPING.DAT", "CONTENT.DAT", "SPREAD.DAT", "CONNECT.DAT",
    "LID_ID.DAT", "DSDSE.CFG", "MAPWORLD.MAP", "SDX_META.DAT", "SD_META.DAT",
    "SDX_MY16.DAT", "INFO", "INFO.TXT",
]

# printf-style name patterns from the same firmware strings.
NAME_FAMILIES = [
    ("NAV%05u.DAT", r"NAV\d{5}\.DAT"),
    ("NAV____%01u.PTH", r"NAV_{4}\d\.PTH"),
    ("LID%05u.dat", r"LID\d{5}\.DAT"),
    ("REL%05u.dat", r"REL\d{5}\.DAT"),
    ("META%04u.dat", r"META\d{4}\.DAT"),
    ("AEX%05u.DAT", r"AEX\d{5}\.DAT"),
    ("%c%d%c%d%c%c.IDX", r"[A-Z]\d+[A-Z]\d+[A-Z]{2}\.IDX"),
    ("*.MAP", r".*\.MAP"),
    ("*.TCI", r".*\.TCI"),
]

TEXT_EXTENSIONS = {".CFG", ".TXT", ".INI", ".XML", ".REG", ""}


# ─── Classification ─────────────────────────────────────────────────────────


def entropy(data: bytes) -> float:
    if not data:
        return 0.0
    counts = collections.Counter(data)
    n = len(data)
    return -sum(c / n * math.log2(c / n) for c in counts.values())


def looks_text(data: bytes) -> bool:
    if not data:
        return False
    if data[:2] in (b"\xff\xfe", b"\xfe\xff"):
        return True
    bad = sum(1 for b in data if b < 0x20 and b not in (9, 10, 13, 12))
    return bad / len(data) < 0.01


def content_kind(head: bytes) -> str:
    """Kind of data from its first bytes."""
    if not head:
        return "empty"
    if cprnav.is_cprnav(head):
        return "cprnav"
    for magic, kind in ((b"ULI ", "uli"), (b"XOZL", "xozl"), (b"\x7fELF", "elf"),
                        (b"SQLite format 3\0", "sqlite"), (b"\x89PNG", "png"),
                        (b"\xff\xd8\xff", "jpeg"), (b"PK\x03\x04", "zip"),
                        (b"\x1f\x8b", "gzip"), (b"RIFF", "riff")):
        if head.startswith(magic):
            return kind
    stripped = head.lstrip(b"\xef\xbb\xbf \t\r\n")
    if stripped.startswith(b"<?xml") or (stripped.startswith(b"<") and looks_text(head)):
        return "xml"
    if looks_text(head):
        return "text"
    return "binary"


def decode_text(data: bytes) -> str:
    if data[:2] == b"\xff\xfe":
        return data[2:].decode("utf-16-le", errors="replace")
    if data[:2] == b"\xfe\xff":
        return data[2:].decode("utf-16-be", errors="replace")
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        return data.decode("latin-1")


@dataclass
class FileInfo:
    path: str                 # relative to the scanned root, "/" separators
    size: int
    kind: str
    entropy: float            # of the first 64 KiB as stored
    unpacked_size: int | None = None
    block_kib: int | None = None
    mode: int | None = None
    blocks: int | None = None
    problems: list = field(default_factory=list)
    sha1: str | None = None

    @property
    def name(self) -> str:
        return self.path.rsplit("/", 1)[-1]

    @property
    def ext(self) -> str:
        return os.path.splitext(self.name)[1].upper()


def inspect_file(path: Path, rel: str, want_hash: bool = False) -> FileInfo:
    size = path.stat().st_size
    with path.open("rb") as f:
        head = f.read(SAMPLE)
        info = FileInfo(rel, size, content_kind(head), round(entropy(head), 3))
        if info.kind == "cprnav":
            try:
                h = cprnav.read_header(f)
                info.unpacked_size = h.unpacked_size
                info.block_kib = h.block_kib
                info.mode = h.mode
                info.blocks = h.num_blocks
                info.problems = cprnav.header_problems(h, size)
            except cprnav.CprError as e:
                info.problems = [str(e)]
        if want_hash:
            f.seek(0)
            info.sha1 = hashlib.file_digest(f, "sha1").hexdigest() \
                if hasattr(hashlib, "file_digest") else _sha1(f)
    return info


def _sha1(f) -> str:
    h = hashlib.sha1()
    for chunk in iter(lambda: f.read(1 << 20), b""):
        h.update(chunk)
    return h.hexdigest()


def walk(root: Path):
    """(absolute path, relative posix path), sorted, not following symlinks."""
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames.sort()
        for name in sorted(filenames):
            p = Path(dirpath) / name
            if p.is_symlink() or not p.is_file():
                continue
            yield p, p.relative_to(root).as_posix()


def scan_tree(root: Path, want_hash: bool = False, progress: bool = True) -> list:
    files = []
    t0 = time.monotonic()
    for i, (p, rel) in enumerate(walk(root), 1):
        files.append(inspect_file(p, rel, want_hash))
        if progress and sys.stderr.isatty() and i % 500 == 0:
            print(f"\r  {i:,} files, {time.monotonic() - t0:.0f} s", end="", file=sys.stderr)
    if progress and sys.stderr.isatty():
        print("\r\033[K", end="", file=sys.stderr)
    return files


def find_cryptnav(root: Path) -> Path | None:
    if root.name.lower() == "cryptnav":
        return root
    for p in sorted(root.iterdir()) if root.is_dir() else []:
        if p.is_dir() and p.name.lower() == "cryptnav":
            return p
    return None


def read_unpacked(path: Path, limit: int | None = None) -> bytes:
    """File contents, unpacking CPRNAV_2 if needed."""
    data = path.read_bytes()
    if cprnav.is_cprnav(data[:12]):
        data = cprnav.decompress(data)
    return data if limit is None else data[:limit]


# ─── Report helpers ─────────────────────────────────────────────────────────


def human(n: float) -> str:
    for unit in ("B", "KB", "MB", "GB"):
        if abs(n) < 1024 or unit == "GB":
            return f"{n:,.0f} {unit}" if unit == "B" else f"{n:,.1f} {unit}"
        n /= 1024
    return str(n)


def table(rows: list, headers: list) -> str:
    cols = list(zip(*([headers] + [[str(c) for c in r] for r in rows]))) if rows else [[h] for h in headers]
    widths = [max(len(c) for c in col) for col in cols]
    def fmt(r):
        return "  ".join(str(c).rjust(w) if i else str(c).ljust(w)
                         for i, (c, w) in enumerate(zip(r, widths)))
    lines = [fmt(headers), "  ".join("-" * w for w in widths)]
    lines += [fmt(r) for r in rows]
    return "\n".join("  " + l for l in lines)


def section(title: str) -> None:
    print(f"\n=== {title} " + "=" * max(0, 70 - len(title)))


def dir_key(rel: str, depth: int) -> str:
    parts = rel.split("/")[:-1]
    return "/".join(parts[:depth]) or "."


def pick_samples(items: list, n: int) -> list:
    """Up to n items spread over the size range (smallest, largest, between)."""
    items = sorted(items, key=lambda f: f.size)
    if n <= 0 or len(items) <= n:
        return items
    if n == 1:
        return [items[-1]]
    idx = sorted({round(i * (len(items) - 1) / (n - 1)) for i in range(n)})
    return [items[i] for i in idx]


# ─── scan ───────────────────────────────────────────────────────────────────


def verify_cprnav(root: Path, files: list, per_ext: int | None) -> dict:
    """Decode CPRNAV_2 files; per_ext None means all of them."""
    by_ext = collections.defaultdict(list)
    for f in files:
        if f.kind == "cprnav":
            by_ext[f.ext].append(f)
    results = {}
    t0 = time.monotonic()
    done = 0
    total = sum(len(v) if per_ext is None else min(len(v), per_ext) for v in by_ext.values())
    for ext, items in sorted(by_ext.items()):
        chosen = items if per_ext is None else pick_samples(items, per_ext)
        r = {"tested": 0, "ok": 0, "failed": [], "unpacked_kinds": collections.Counter(),
             "unpacked_entropy": [], "seconds": 0.0, "bytes": 0}
        for f in chosen:
            t1 = time.monotonic()
            try:
                out = read_unpacked(root / f.path)
                if len(out) != f.unpacked_size:
                    raise cprnav.CprError(f"unpacked {len(out)} bytes, header says {f.unpacked_size}")
                r["ok"] += 1
                r["bytes"] += len(out)
                r["unpacked_kinds"][content_kind(out[:SAMPLE])] += 1
                r["unpacked_entropy"].append(entropy(out[:SAMPLE]))
            except cprnav.CprError as e:
                r["failed"].append(f"{f.path}: {e}")
            r["tested"] += 1
            r["seconds"] += time.monotonic() - t1
            done += 1
            if sys.stderr.isatty():
                print(f"\r  decoding {done:,}/{total:,} ({time.monotonic() - t0:.0f} s)",
                      end="", file=sys.stderr)
        r["unpacked_kinds"] = dict(r["unpacked_kinds"])
        e = r.pop("unpacked_entropy")
        r["unpacked_entropy_avg"] = round(sum(e) / len(e), 3) if e else None
        r["unpacked_entropy_max"] = round(max(e), 3) if e else None
        results[ext or "(none)"] = r
    if sys.stderr.isatty():
        print("\r\033[K", end="", file=sys.stderr)
    return results


def print_text_files(root: Path, files: list, max_lines: int) -> list:
    """Print small text configs (unpacking CPRNAV_2). Returns what was shown."""
    shown = []
    for f in files:
        if f.ext not in TEXT_EXTENSIONS and f.name.upper() not in KNOWN_FILES:
            continue
        if (f.unpacked_size or f.size) > TEXT_MAX:
            continue
        if f.kind not in ("text", "xml", "cprnav"):
            continue
        try:
            data = read_unpacked(root / f.path)
        except cprnav.CprError:
            continue
        kind = content_kind(data[:SAMPLE])
        if kind not in ("text", "xml"):
            continue
        text = decode_text(data)
        lines = text.splitlines()
        print(f"\n--- {f.path} ({human(len(data))}{', CPRNAV_2' if f.kind == 'cprnav' else ''}, "
              f"{len(lines)} lines)")
        if kind == "xml":
            tags = collections.Counter(re.findall(r"<([A-Za-z_][\w.\-:]*)", text))
            print("    XML elements: " + ", ".join(f"{t}x{c}" if c > 1 else t
                                                   for t, c in list(tags.items())[:40]))
        else:
            for line in lines[:max_lines]:
                print("    " + line[:160])
            if len(lines) > max_lines:
                print(f"    ... ({len(lines) - max_lines} more lines)")
        shown.append({"path": f.path, "kind": kind, "lines": len(lines)})
    return shown


def cmd_scan(args) -> int:
    root = args.root.resolve()
    if not root.is_dir():
        raise SystemExit(f"not a directory: {root}")
    files = scan_tree(root)
    cn = find_cryptnav(root)

    section("Summary")
    total = sum(f.size for f in files)
    print(f"  root:      {root}")
    print(f"  cryptnav:  {cn.relative_to(root).as_posix() if cn else 'NOT FOUND'}")
    print(f"  files:     {len(files):,}   total {human(total)}")
    cp = [f for f in files if f.kind == "cprnav"]
    if cp:
        u = sum(f.unpacked_size or 0 for f in cp)
        p = sum(f.size for f in cp)
        print(f"  CPRNAV_2:  {len(cp):,} files, {human(p)} packed -> {human(u)} unpacked")

    section("File kinds")
    kinds = collections.defaultdict(lambda: [0, 0])
    for f in files:
        kinds[f.kind][0] += 1
        kinds[f.kind][1] += f.size
    print(table([(k, f"{c:,}", human(s)) for k, (c, s) in
                 sorted(kinds.items(), key=lambda x: -x[1][1])], ["kind", "files", "size"]))

    section("Extensions")
    exts = collections.defaultdict(list)
    for f in files:
        exts[f.ext or "(none)"].append(f)
    rows = []
    for ext, items in sorted(exts.items(), key=lambda x: -sum(f.size for f in x[1])):
        kc = collections.Counter(f.kind for f in items)
        ent = sum(f.entropy for f in items) / len(items)
        rows.append((ext, f"{len(items):,}", human(sum(f.size for f in items)),
                     ", ".join(f"{k} {c}" for k, c in kc.most_common()), f"{ent:.2f}"))
    print(table(rows, ["ext", "files", "size", "kinds", "entropy"]))

    section(f"Directories (depth {args.depth})")
    dirs = collections.defaultdict(lambda: [0, 0, collections.Counter()])
    for f in files:
        d = dirs[dir_key(f.path, args.depth)]
        d[0] += 1
        d[1] += f.size
        d[2][f.ext or "(none)"] += 1
    print(table([(d, f"{c:,}", human(s), ", ".join(f"{e} {n}" for e, n in ec.most_common(4)))
                 for d, (c, s, ec) in sorted(dirs.items())], ["directory", "files", "size", "main extensions"]))

    section("Files the firmware looks for")
    by_name = collections.defaultdict(list)
    for f in files:
        by_name[f.name.upper()].append(f)
    rows = []
    for name in KNOWN_FILES:
        for f in by_name.get(name, []):
            rows.append((name, f.path, f.kind, human(f.size),
                         human(f.unpacked_size) if f.unpacked_size is not None else ""))
        if name not in by_name:
            rows.append((name, "-", "", "", ""))
    print(table(rows, ["name", "path", "kind", "size", "unpacked"]))

    section("File-name families (firmware name patterns)")
    rows = []
    for label, rx in NAME_FAMILIES:
        r = re.compile(rx, re.IGNORECASE)
        hits = [f for f in files if r.fullmatch(f.name)]
        if hits:
            kc = collections.Counter(f.kind for f in hits)
            folders = sorted({dir_key(f.path, 99) for f in hits})
            rows.append((label, f"{len(hits):,}", human(sum(f.size for f in hits)),
                         ", ".join(f"{k} {c}" for k, c in kc.most_common()),
                         f"{len(folders)} folder(s), e.g. {folders[0]}"))
    print(table(rows, ["pattern", "files", "size", "kinds", "where"]) if rows else "  none matched")

    section("CPRNAV_2 container details")
    if cp:
        for label, key in (("block size (KiB)", "block_kib"), ("mode", "mode")):
            c = collections.Counter(getattr(f, key) for f in cp)
            print(f"  {label}: " + ", ".join(f"{k}: {n:,}" for k, n in c.most_common()))
        bad = [f for f in cp if f.problems]
        print(f"  header problems: {len(bad)}")
        for f in bad[:20]:
            print(f"    {f.path}: {'; '.join(f.problems)}")
    else:
        print("  no CPRNAV_2 files")

    section("High-entropy files that are not CPRNAV_2 (compressed or encrypted?)")
    hi = [f for f in files if f.kind == "binary" and f.entropy >= HIGH_ENTROPY and f.size >= 4096]
    if hi:
        c = collections.defaultdict(lambda: [0, 0])
        for f in hi:
            c[(dir_key(f.path, args.depth), f.ext)][0] += 1
            c[(dir_key(f.path, args.depth), f.ext)][1] += f.size
        print(table([(d, e, f"{n:,}", human(s)) for (d, e), (n, s) in sorted(c.items())],
                    ["directory", "ext", "files", "size"]))
        big = max(hi, key=lambda f: f.size)
        with (root / big.path).open("rb") as fh:
            print(f"  first bytes of the largest, {big.path}: {fh.read(32).hex(' ')}")
    else:
        print("  none")

    section("Text and XML files")
    shown = print_text_files(root, files, args.max_lines)
    if not shown:
        print("  none")

    verify = None
    if args.verify:
        n = None if args.verify == "all" else int(args.verify)
        section(f"Decode test ({'all files' if n is None else f'up to {n} per extension'})")
        verify = verify_cprnav(root, files, n)
        rows = []
        for ext, r in verify.items():
            speed = r["bytes"] / r["seconds"] / 1e6 if r["seconds"] else 0
            rows.append((ext, r["tested"], r["ok"], len(r["failed"]),
                         ", ".join(f"{k} {c}" for k, c in r["unpacked_kinds"].items()),
                         r["unpacked_entropy_avg"], f"{speed:.1f} MB/s"))
        print(table(rows, ["ext", "tested", "ok", "failed", "unpacked kinds", "entropy", "speed"]))
        for r in verify.values():
            for msg in r["failed"][:10]:
                print("  FAIL " + msg)

    if args.json:
        report = {"root": str(root), "cryptnav": str(cn) if cn else None,
                  "files": [asdict(f) for f in files], "text_files": shown, "verify": verify}
        args.json.write_text(json.dumps(report, indent=1))
        print(f"\nJSON report: {args.json}")

    failed = sum(len(r["failed"]) for r in verify.values()) if verify else 0
    return 1 if failed else 0


# ─── compare ────────────────────────────────────────────────────────────────


def cmd_compare(args) -> int:
    a_root, b_root = args.old.resolve(), args.new.resolve()
    a = {f.path.lower(): f for f in scan_tree(a_root, args.hash)}
    b = {f.path.lower(): f for f in scan_tree(b_root, args.hash)}
    only_a = sorted(set(a) - set(b))
    only_b = sorted(set(b) - set(a))
    both = sorted(set(a) & set(b))
    same_size = [k for k in both if a[k].size == b[k].size]
    identical = [k for k in both if args.hash and a[k].sha1 == b[k].sha1]

    section("Summary")
    print(f"  old: {a_root}  ({len(a):,} files, {human(sum(f.size for f in a.values()))})")
    print(f"  new: {b_root}  ({len(b):,} files, {human(sum(f.size for f in b.values()))})")
    print(f"  only in old: {len(only_a):,}   only in new: {len(only_b):,}   in both: {len(both):,}")
    print(f"  in both with the same size: {len(same_size):,}"
          + (f"   identical content: {len(identical):,}" if args.hash else
             "   (use --hash to compare contents)"))

    section(f"By directory (depth {args.depth})")
    agg = collections.defaultdict(lambda: [0, 0, 0, 0, 0, 0])  # files a, files b, size a, size b, changed, kinds
    for k, f in a.items():
        d = agg[dir_key(f.path, args.depth).lower()]
        d[0] += 1
        d[2] += f.size
    for k, f in b.items():
        d = agg[dir_key(f.path, args.depth).lower()]
        d[1] += 1
        d[3] += f.size
        if k in a and (a[k].size != f.size or (args.hash and a[k].sha1 != f.sha1)):
            d[4] += 1
    print(table([(d, f"{v[0]:,}", f"{v[1]:,}", human(v[2]), human(v[3]), human(v[3] - v[2]), f"{v[4]:,}")
                 for d, v in sorted(agg.items())],
                ["directory", "files old", "files new", "size old", "size new", "delta", "changed"]))

    section("By extension")
    agg = collections.defaultdict(lambda: [0, 0, 0, 0])
    for f in a.values():
        agg[f.ext or "(none)"][0] += 1
        agg[f.ext or "(none)"][2] += f.size
    for f in b.values():
        agg[f.ext or "(none)"][1] += 1
        agg[f.ext or "(none)"][3] += f.size
    print(table([(e, f"{v[0]:,}", f"{v[1]:,}", human(v[2]), human(v[3])) for e, v in sorted(agg.items())],
                ["ext", "files old", "files new", "size old", "size new"]))

    kind_changes = collections.Counter((a[k].kind, b[k].kind) for k in both if a[k].kind != b[k].kind)
    if kind_changes:
        section("Files whose kind changed")
        for (ka, kb), n in kind_changes.most_common():
            print(f"  {ka} -> {kb}: {n:,}")

    for title, keys, src in (("Only in old", only_a, a), ("Only in new", only_b, b)):
        if keys:
            section(f"{title} (first {args.list})")
            for k in keys[:args.list]:
                print(f"  {src[k].path}  {human(src[k].size)}")

    section("Differences in small text files")
    any_diff = False
    for k in both:
        fa, fb = a[k], b[k]
        if (fa.unpacked_size or fa.size) > TEXT_MAX or (fb.unpacked_size or fb.size) > TEXT_MAX:
            continue
        if fa.kind not in ("text", "xml", "cprnav") or fb.kind not in ("text", "xml", "cprnav"):
            continue
        if fa.ext not in TEXT_EXTENSIONS and fa.name.upper() not in KNOWN_FILES:
            continue
        try:
            da, db = read_unpacked(a_root / fa.path), read_unpacked(b_root / fb.path)
        except cprnav.CprError:
            continue
        if da == db or content_kind(da[:SAMPLE]) != "text" or content_kind(db[:SAMPLE]) != "text":
            continue
        any_diff = True
        diff = list(difflib.unified_diff(decode_text(da).splitlines(), decode_text(db).splitlines(),
                                         f"old/{fa.path}", f"new/{fb.path}", lineterm="", n=1))
        for line in diff[:args.max_lines]:
            print("  " + line[:160])
        if len(diff) > args.max_lines:
            print(f"  ... ({len(diff) - args.max_lines} more diff lines)")
    if not any_diff:
        print("  none")

    if args.json:
        report = {"old": str(a_root), "new": str(b_root), "only_old": [a[k].path for k in only_a],
                  "only_new": [b[k].path for k in only_b],
                  "changed": [b[k].path for k in both if a[k].size != b[k].size
                              or (args.hash and a[k].sha1 != b[k].sha1)],
                  "old_files": [asdict(f) for f in a.values()],
                  "new_files": [asdict(f) for f in b.values()]}
        args.json.write_text(json.dumps(report, indent=1))
        print(f"\nJSON report: {args.json}")
    return 0


# ─── extract ────────────────────────────────────────────────────────────────


def _inside(child: Path, parent: Path) -> bool:
    child, parent = child.resolve(), parent.resolve()
    return child == parent or parent in child.parents


def cmd_extract(args) -> int:
    root, out = args.root.resolve(), args.out_dir.resolve()
    if _inside(out, root) or _inside(root, out):
        raise SystemExit("OUTDIR and ROOT must not contain each other; refusing")
    manifest = []
    rc = 0
    n_unpacked = n_copied = n_skipped = 0
    for p, rel in walk(root):
        if args.match and not any(fnmatch.fnmatch(rel.lower(), m.lower()) for m in args.match):
            continue
        dst = out / rel
        with p.open("rb") as f:
            is_cpr = cprnav.is_cprnav(f.read(12))
        if not is_cpr and not args.copy_plain:
            continue
        if dst.exists() and not args.force:
            n_skipped += 1
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        entry = {"path": rel, "size": p.stat().st_size}
        if is_cpr:
            try:
                data = cprnav.decompress(p.read_bytes())
            except cprnav.CprError as e:
                print(f"FAIL {rel}: {e}", file=sys.stderr)
                rc = 1
                continue
            dst.write_bytes(data)
            entry.update(cprnav=True, unpacked_size=len(data))
            n_unpacked += 1
        else:
            shutil.copyfile(p, dst)
            entry.update(cprnav=False)
            n_copied += 1
        manifest.append(entry)
    out.mkdir(parents=True, exist_ok=True)
    (out / "_extract_manifest.json").write_text(json.dumps(
        {"root": str(root), "files": manifest}, indent=1))
    print(f"unpacked {n_unpacked:,}, copied {n_copied:,}, skipped existing {n_skipped:,} -> {out}")
    return rc


# ─── main ───────────────────────────────────────────────────────────────────


def main(argv: list | None = None) -> int:
    ap = argparse.ArgumentParser(description="Read-only inspector for Navi 600/900 map SD contents")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("scan", help="inventory one card")
    p.add_argument("root", type=Path)
    p.add_argument("--verify", metavar="N|all",
                   help="decode up to N CPRNAV_2 files per extension, or all of them")
    p.add_argument("--depth", type=int, default=3, help="directory depth for summaries")
    p.add_argument("--max-lines", type=int, default=60, help="lines shown per text file")
    p.add_argument("--json", type=Path, help="also write a JSON report here")

    p = sub.add_parser("compare", help="compare two cards")
    p.add_argument("old", type=Path)
    p.add_argument("new", type=Path)
    p.add_argument("--hash", action="store_true", help="hash files to find identical content")
    p.add_argument("--depth", type=int, default=3)
    p.add_argument("--list", type=int, default=40, help="files listed as only-old/only-new")
    p.add_argument("--max-lines", type=int, default=80, help="diff lines shown per file")
    p.add_argument("--json", type=Path)

    p = sub.add_parser("extract", help="write unpacked copies of CPRNAV_2 files")
    p.add_argument("root", type=Path)
    p.add_argument("out_dir", type=Path)
    p.add_argument("--match", action="append", metavar="GLOB",
                   help="only paths matching this glob (case-insensitive; repeatable)")
    p.add_argument("--copy-plain", action="store_true", help="also copy files that are not CPRNAV_2")
    p.add_argument("--force", action="store_true", help="overwrite existing output files")

    args = ap.parse_args(argv)
    if args.cmd == "scan" and args.verify and args.verify != "all" and not args.verify.isdigit():
        ap.error("--verify takes a number or 'all'")
    return {"scan": cmd_scan, "compare": cmd_compare, "extract": cmd_extract}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
