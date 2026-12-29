import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dec'))
from rnwdec2 import all_blocks
from xjoin import link_rec, link_lists, neighbours2, tile_files
_cache = {}
def blk(f, P):
    if f not in _cache: _cache[f] = all_blocks(f)
    d, hs = _cache[f]; return d, next(h for h in hs if h['P'] == P)
def children(d, h):
    """section 2 of a main-road block: 24-byte entries (u32 page|flags, u32 sub-tile id, ...), one per detail block."""
    o, n = h['secs'].get(2, (0, 0)); out = []
    for i in range(n):
        fl, sid = struct.unpack_from('<II', d, h['P'] + o + 24 * i)
        fs = tile_files().get(sid >> 16, [])
        out.append((fs[0] if len(fs) == 1 else None, fl >> 12 << 12))
    return out
def expand_dir(key, rev):
    """members used when the level-1 link is travelled forward (rev False) or backward, in travel order.
    Divided roads list both carriageways as pairs: bit 13 = carriageway of the link direction,
    bit 14 = opposite carriageway; members without either serve both directions."""
    m = [(kk, dr) for kk, dr, fl in expand(key, flags=True) if not (fl & (0x4000 if not rev else 0x2000))]
    return m[::-1] if rev else m
def expand(key, flags=False):
    """level-1 link -> [((file, page, link), dirbit)] from list bit 3, block from section 3 index."""
    f, P, k = key; d, h = blk(f, P); nb = children(d, h)
    out = []
    for x, idx in link_lists(d, h, k).get(3, []):
        fb = nb[idx - 1] if 0 < idx <= len(nb) else (None, None)
        out.append(((fb[0], fb[1], x & 0x3ff), x >> 15, x & 0x6000) if flags else ((fb[0], fb[1], x & 0x3ff), x >> 15))   # idx is 1-based
    return out
if __name__ == '__main__':
    from routers import Card
    c = Card(); c.connect(navpaths.ORIGIN)
    want = {('nav29317.dat', 1261568, 98): (189, 22), ('nav29317.dat', 1261568, 60): (155, 7), ('nav29317.dat', 622592, 58): (1054, 73),
            ('nav29090.dat', 1736704, 170): (3222, 151), ('nav29090.dat', 1736704, 171): (691, 34)}
    for key, (dm, dt) in want.items():
        ex = expand(key); found = [(kk, dr) for kk, dr in ex if kk in c.L]
        print(f'{key[0][3:8]} {key[1]} {key[2]}: radio {dm} m {dt} s | bit3 {len(ex)} entries, {len(found)} in detail graph: '
              f'{sum(c.L[k]["len"] for k, _ in found):.0f} m {sum(c.cost(k) for k, _ in found):.1f} s (no turns)')
        print('      ', [(kk[0][3:8] if kk[0] else None, kk[1], kk[2], dr) for kk, dr in ex][:10])
