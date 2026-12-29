import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, collections, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rnwdec2 import all_blocks, nodes
from nodeinfo import node_records
C = math.cos(math.radians(40.8)); M = 111320
def link_rec(d, h, k):
    return struct.unpack_from('<6H', d, h['P'] + h['secs'][5][0] + 12 * (k - 1))
def link_lists(d, h, k):
    f0, f1, f2, f3, mask, off = link_rec(d, h, k); p = h['P'] + off; out = {}
    for bit in range(16):
        if mask >> bit & 1:
            lo, lc = struct.unpack_from('<HH', d, p); p += 4
            out[bit] = [struct.unpack_from('<HH', d, h['P'] + lo + 4 * i) for i in range(lc)]
    return out
def neighbours(d, h):
    o3, n3 = h['secs'].get(3, (0, 0))
    return [struct.unpack_from('<I', d, h['P'] + o3 + 24 * i)[0] >> 12 << 12 for i in range(n3)]
def link_ends(d, h):
    """link -> {0: node, 1: node} with 10-bit indexes."""
    e = collections.defaultdict(dict)
    for r in node_records(d, h):
        ao, ac = r['pairs'][-1]
        for x in struct.unpack_from(f'<{ac}H', d, h['P'] + ao): e[x & 0x3ff][x >> 15] = r['i']
    return e
import os
from rnwdec2 import D
_tilemap = None
def tile_files():
    global _tilemap
    if _tilemap is None:
        _tilemap = {}
        for f in os.listdir(D):
            if f.startswith('nav') and f != 'nav_root.dat':
                with open(os.path.join(D, f), 'rb') as fh: _tilemap.setdefault(struct.unpack('<I', fh.read(4))[0] >> 16, []).append(f)
    return _tilemap
def neighbours2(d, h):
    """[(file, page)] for section 3 entries; file from the upper half of the sub-tile id."""
    o3, n3 = h['secs'].get(3, (0, 0)); out = []
    for i in range(n3):
        fl, sid = struct.unpack_from('<II', d, h['P'] + o3 + 24 * i)
        fs = tile_files().get(sid >> 16, [])
        out.append((fs[0] if len(fs) == 1 else None, fl >> 12 << 12))
    return out
