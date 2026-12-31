"""fix_orphans.py RNW [file...] : copies and externals (kinds 4-7) without list 4 (detached duplicates) get f1 bits 11-12 (0x1800),
so the route search never explores them (0x2f6dd8). Patched in place: same size, same key."""
import sys, os, struct, collections
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__)))); import navpaths
from rnwdec2 import blocks_of
rnw = sys.argv[1]; files = sys.argv[2:] or sorted(f for f in os.listdir(rnw) if f.startswith('nav') and f.endswith('.dat'))
tot = collections.Counter()
for f in files:
    p = os.path.join(rnw, f); d = bytearray(open(p, 'rb').read()); ch = 0
    for h in blocks_of(bytes(d)):
        P = h['P']
        try:
            mask, toff = struct.unpack_from('<HH', d, P + 0x16)
            bits = [x for x in range(16) if mask >> x & 1]
            if 5 not in bits: continue
            o, n = struct.unpack_from('<HH', d, P + toff + 4 * bits.index(5))
        except struct.error: continue
        for i in range(n):
            q = P + o + 12 * i; f0, f1, f2, f3, m = struct.unpack_from('<5H', d, q)
            if (f0 >> 13) in (4, 5, 6, 7) and not m >> 4 & 1:
                tot['orphan copies'] += 1
                if f1 & 0x1800 != 0x1800: struct.pack_into('<H', d, q + 2, f1 | 0x1800); ch += 1; tot['patched'] += 1
    if ch: open(p + '.tmp', 'wb').write(d); os.replace(p + '.tmp', p); tot['files'] += 1
print(dict(tot))
