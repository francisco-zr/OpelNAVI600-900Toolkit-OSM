import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rnwdec2 import D, all_blocks, nodes
from score import score
K = 360 / 2**32
BB = (0.45, 40.75, 0.60, 40.87)
def link_shapes(d, h, S):
    P = h['P']; sh = h['shift']; o4, n4 = h['secs'][4]; o5, n5 = h['secs'][5]; o8, _ = h['secs'][8]
    raw = [struct.unpack_from('<hh', d, P + o8 + 4 * k) for k in range(n4)]
    ends = collections.defaultdict(dict)
    for i in range(n4):
        a, b, n, off = struct.unpack_from('<BBHH', d, P + o4 + 6 * i)
        lo, lc = struct.unpack_from('<HH', d, P + off + 4 * (n - 2))
        for x in struct.unpack_from(f'<{lc}H', d, P + lo): ends[x & 0x7ff][x >> 15] = i
    out = []
    for k in range(1, n5 + 1):
        *f, mask, off = struct.unpack_from('<6H', d, P + o5 + 12 * (k - 1))
        e = ends.get(k, {})
        if 0 not in e or 1 not in e: continue
        X, Y = h['lon'] + (raw[e[0]][0] << sh), h['lat'] + (raw[e[0]][1] << sh)
        line = [(X * K, Y * K)]
        if mask >> 1 & 1:
            lo, lc = struct.unpack_from('<HH', d, P + off + 4 * (mask & 1))
            for j in range(lc):
                a, c = struct.unpack_from('<bb', d, P + lo + 2 * j); X += a << S; Y += c << S; line.append((X * K, Y * K))
        line.append(((h['lon'] + (raw[e[1]][0] << sh)) * K, (h['lat'] + (raw[e[1]][1] << sh)) * K))
        out.append(dict(k=k, f=f, line=line, shaped=bool(mask >> 1 & 1)))
    return out
if __name__ == '__main__':
    tab = collections.defaultdict(lambda: collections.defaultdict(list))
    for f in sorted(os.listdir(D)):
        if not f.startswith('nav') or f == 'nav_root.dat': continue
        d, hs = all_blocks(f)
        for h in hs:
            if h['mask'] == 0x53f or 8 not in h['secs'] or 4 not in h['secs']: continue
            ns = nodes(d, h)
            if not any(BB[0] <= x <= BB[2] and BB[1] <= y <= BB[3] for x, y in ns): continue
            for S in range(4, 12):
                tab[h['shift']][S] += [p for l in link_shapes(d, h, S) if l['shaped'] for p in l['line'][1:-1]]
    for sh in sorted(tab):
        print('block shift', sh, ' '.join(f"S={S}:{(score(v) or (0, 0))[1]:.0%}({len(v)})" for S, v in sorted(tab[sh].items())))
