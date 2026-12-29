import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import json, math, collections, struct, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nodes import blocks
K = 360 / 2**32
ways = json.load(open(_os.path.join(navpaths.WORK, 'emu/dec/osm_tortosa.json')))
C = math.cos(math.radians(40.8)); M = 111320
grid = collections.defaultdict(list)
for w in ways:
    c = w['c']
    for (x0, y0), (x1, y1) in zip(c, c[1:]):
        n = max(1, int(math.hypot((x1 - x0) * C, y1 - y0) * M / 5))
        for k in range(n + 1):
            x = x0 + (x1 - x0) * k / n; y = y0 + (y1 - y0) * k / n
            grid[(int(x * C * M // 20), int(y * M // 20))].append((x, y))
def dist(x, y):
    gx, gy = int(x * C * M // 20), int(y * M // 20); best = 1e9
    for i in (-1, 0, 1):
        for j in (-1, 0, 1):
            for px, py in grid.get((gx + i, gy + j), ()):
                best = min(best, math.hypot((px - x) * C, py - y) * M)
    return best
def score(pts):
    pts = [p for p in pts if 0.31 < p[0] < 0.79 and 40.66 < p[1] < 40.99]
    if not pts: return None
    return len(pts), sum(dist(*p) < 15 for p in pts) / len(pts)
if __name__ == '__main__':
    allnodes = []; shapes = collections.defaultdict(list)
    for f in ('nav29367.dat', 'nav29317.dat', 'nav29090.dat'):
        for b in blocks(f):
            d, P = b['d'], b['P']; lon, lat = b['lon'], b['lat']
            o6, n6 = b['secs'][6]
            nodes = [struct.unpack_from('<hh', d, P + o6 + 4 * k) for k in range(n6)]
            allnodes += [((lon + (a << 7)) * K, (lat + (c << 7)) * K) for a, c in nodes]
            o5, n5 = b['secs'][5]
            for i in range(n5):
                *_, mask, off = struct.unpack_from('<6H', d, P + o5 + 12 * i)
                p = P + off; lists = {}
                for bit in range(16):
                    if mask >> bit & 1: lists[bit] = struct.unpack_from('<HH', d, p); p += 4
                if 5 in lists:
                    so, sc = lists[5]
                    raw = [struct.unpack_from('<hh', d, P + so + 4 * k) for k in range(sc)]
                    for s in (5, 6, 7, 8):
                        shapes[('abs', s)] += [((lon + (a << s)) * K, (lat + (c << s)) * K) for a, c in raw]
                    # cumulative deltas from the tile reference
                    x, y = 0, 0; cum = []
                    for a, c in raw: x += a; y += c; cum.append((x, y))
                    for s in (0, 3, 5, 7):
                        shapes[('cum', s)] += [((lon + (a << s)) * K, (lat + (c << s)) * K) for a, c in cum]
    print('nodes shift7', score(allnodes))
    for k, v in shapes.items(): print('shape', k, score(v))
