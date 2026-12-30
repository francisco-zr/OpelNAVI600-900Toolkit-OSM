"""Place rewritten road blocks at any size and update every reference to them.

A block key is (u32 flags, u32 id): flags = page | 0x409 (or 0x9), id = (tile id >> 16) << 16 | used size. Changing a
block's size changes its id; moving it changes its page. Keys are cited by the sub-tile table of each navNNNNN.dat,
by the parent (section 1), child (section 2) and neighbour (section 3) entries of blocks in any tile file, and by
the display map's map/*.tci key lists. On the 2020 card all 345,180 such references lie at 4-byte aligned offsets
(one unaligned match, in a far tile, is a coincidence), and no other file holds block keys or nav file sizes;
the files signed by the card (SDX_META.DAT's list) are not among them.

relink() puts each new block back in its own pages when it fits there, else at the end of its file (the old
pages are zeroed), sets the file size in the tile header, and rewrites every aligned key that names a changed
block, in all tile files of the region and in the .tci files.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import os, struct, collections
try: import numpy as np
except ImportError: np = None   # slower search without numpy

PAGE = 0x1000


def tile_files(rnw):
    """{tile id >> 16: file name} of the region's tile files"""
    out = {}
    for f in os.listdir(rnw):
        if f.startswith('nav') and f.endswith('.dat') and f != 'nav_root.dat':
            with open(os.path.join(rnw, f), 'rb') as fh: out[struct.unpack('<I', fh.read(4))[0] >> 16] = f
    return out


def block_pages(d):
    """pages that start a block: header word 3 = 0xb800, word at 0x12 = 0x1a"""
    return [P for P in range(PAGE, len(d), PAGE) if struct.unpack_from('<H', d, P + 6)[0] == 0xb800 and struct.unpack_from('<H', d, P + 0x12)[0] == 0x1a]


def pad(b):
    return bytes(b) + bytes(-len(b) % PAGE)


def relink(blocks, rnw, tci_dir=None, base=None, log=print):
    """blocks: {(file, page): bytes} new contents (word 0 = used size), placed in files taken from base
    ({file: bytes}, e.g. files with in-place patches) or else from rnw.
    Returns (files {name: bytes} that changed, tci {path: bytes} that changed, moves {(file, old page): new page},
    keys {(file, old page): (old key, new key)})."""
    base = base or {}
    hi = tile_files(rnw); hi_of = {f: h for h, f in hi.items()}
    data = {}
    def get(f):
        if f not in data:
            data[f] = bytearray(base[f] if f in base else open(os.path.join(rnw, f), 'rb').read())
        return data[f]
    # ---- placement
    moves = {}; old_size = {}; new_size = {}; stats = collections.Counter()
    for f in sorted({f for f, P in blocks}):
        d = get(f); orig = open(os.path.join(rnw, f), 'rb').read()
        pages = block_pages(orig) + [len(orig)]
        span = {P: pages[i + 1] - P for i, P in enumerate(pages[:-1])}
        for P in sorted(P for f2, P in blocks if f2 == f):
            b = blocks[(f, P)]; used = struct.unpack_from('<H', b, 0)[0]
            if used > len(b) or used == 0: raise ValueError(f'{f} {P:#x}: used size {used:#x} does not match {len(b):#x} bytes')
            old_size[(f, P)] = struct.unpack_from('<H', orig, P)[0]; new_size[(f, P)] = used
            b = pad(b)
            if P not in span: raise ValueError(f'{f} {P:#x}: no block there on the card')
            if len(b) <= span[P]:
                d[P:P + span[P]] = b + bytes(span[P] - len(b)); stats['blocks in place'] += 1
            else:
                d[P:P + span[P]] = bytes(span[P])
                if len(d) % PAGE: d += bytes(-len(d) % PAGE)
                moves[(f, P)] = len(d); d += b; stats['blocks moved to the end of their file'] += 1
        struct.pack_into('<I', d, 4, len(d))
    # ---- old and new keys: (tile hi, old page, old id) -> (new page, new id)
    remap = {}
    for (f, P), used in new_size.items():
        h = hi_of[f]; old_id = h << 16 | old_size[(f, P)]; nP = moves.get((f, P), P)
        if (nP, used) != (P, old_size[(f, P)]): remap[(P, old_id)] = (nP, h << 16 | used)
    if not remap:
        return {f: bytes(d) for f, d in data.items()}, {}, moves, {}
    old_ids = sorted({i for P, i in remap})
    keys = {}

    def candidates(buf):
        """word indexes i where word i + 1 is an old id (aligned to 4 bytes)"""
        if np is not None:
            a = np.frombuffer(bytes(buf[:len(buf) // 4 * 4]), dtype='<u4')
            return [int(i) for i in np.nonzero(np.isin(a[1:], np.array(old_ids, dtype='<u4')))[0]]
        out = []
        for oid in old_ids:
            pat = struct.pack('<I', oid); j = buf.find(pat, 4)
            while j >= 0:
                if j % 4 == 0: out.append(j // 4 - 1)
                j = buf.find(pat, j + 1)
        return sorted(out)

    def rewrite(buf, name):
        hit = candidates(buf)
        n = 0
        for i in hit:
            fl, sid = struct.unpack_from('<II', buf, 4 * i)
            if fl & 0xfff not in (0x409, 0x9): continue
            r = remap.get((fl >> 12 << 12, sid))
            if r is None: continue
            nfl = r[0] | fl & 0xfff
            struct.pack_into('<II', buf, 4 * i, nfl, r[1]); n += 1
            keys.setdefault((hi[sid >> 16], fl >> 12 << 12), (struct.pack('<II', fl, sid), struct.pack('<II', nfl, r[1])))
        return n
    # ---- every tile file of the region (blocks of any file may cite a changed block)
    files_out = {}
    for f in sorted(hi.values()):
        d = get(f) if f in data or f in base else bytearray(open(os.path.join(rnw, f), 'rb').read())
        n = rewrite(d, f)
        if n: stats['key references rewritten in tile files'] += n
        if n or f in data: files_out[f] = bytes(d)
    tci_out = {}
    if tci_dir and os.path.isdir(tci_dir):
        for fn in sorted(os.listdir(tci_dir)):
            if not fn.lower().endswith('.tci'): continue
            p = os.path.join(tci_dir, fn); d = bytearray(open(p, 'rb').read())
            n = rewrite(d, fn)
            if n: tci_out[fn] = bytes(d); stats['key references rewritten in .tci files'] += n
    stats['keys changed'] = len(remap)
    log('relink', dict(stats))
    return files_out, tci_out, moves, keys


def map_dir(rnw):
    """the display map folder (data/data/map) of the card that holds rnw (data/data/rnw/<group>/<region>)"""
    return os.path.normpath(os.path.join(rnw, '..', '..', '..', 'map'))
