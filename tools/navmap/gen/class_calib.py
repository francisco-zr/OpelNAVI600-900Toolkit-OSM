"""Card road class and urban flag against OSM tags, on a sample of main blocks of the original card.

python class_calib.py CELLDIR [n_mains] [seed]

Each card detail link (own, kind 0) is paired with the OSM car way nearest to its midpoint (within 10 m, heading
within 20 degrees). Prints, per OSM highway type (and per road-number prefix for the main types), the card's class
(f0 & 7) and urban flag (f1 bit 6) weighted by length. The generator's CLASS table and urban rule are checked
against this.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, math, random, collections, re
from rnwdec2 import all_blocks
from blockmodel import parse
import fringe
from osm_cells import load_region

U = 2 ** 32 / 360


def heading(a, b):
    k = math.cos(math.radians((a[1] + b[1]) / 2))
    return math.degrees(math.atan2((b[0] - a[0]) * k, b[1] - a[1])) % 180


BOX = tuple(map(float, os.environ['CALIB_BOX'].split(','))) if os.environ.get('CALIB_BOX') else (-10, 35.8, 4.5, 44)


def main(celldir, n=12, seed=1):
    rng = random.Random(seed)
    files = [f for f in sorted(os.listdir(navpaths.RNW)) if f.startswith('nav') and f not in ('nav_root.dat', 'nav00001.dat')]
    by_hi = {struct.unpack('<I', open(os.path.join(navpaths.RNW, g), 'rb').read(4))[0] >> 16: g for g in files}
    tab = collections.defaultdict(lambda: collections.Counter()); urb = collections.defaultdict(lambda: collections.Counter())
    done = 0
    for f in rng.sample(files, len(files)):
        if done >= n: break
        d, hs = all_blocks(f); Ps = sorted(h['P'] for h in hs) + [len(d)]
        mains = [h for h in hs if 2 in h['secs'] and 5 in h['secs']]
        if not mains: continue
        h = rng.choice(mains); M = parse(bytes(d[h['P']:Ps[Ps.index(h['P']) + 1]]))
        lon, lat = M['hdr']['lon'] / U, M['hdr']['lat'] / U
        if not (BOX[0] < lon < BOX[2] and BOX[1] < lat < BOX[3]): continue   # default: mainland and Balearics
        kids = []
        for hd, tl, pay in M['s2']:
            P = struct.unpack_from('<I', hd)[0] >> 12 << 12; fid = struct.unpack_from('<I', hd, 4)[0] >> 16
            kf = by_hi.get(fid)
            if kf: kids.append((kf, P))
        cl = []
        for kf, P in kids:
            dk = open(os.path.join(navpaths.RNW, kf), 'rb').read(); K = parse(dk[P:P + 0x10000])
            for k, l in enumerate(K.get('s5', []), 1):
                if l[0] >> 13: continue
                ln = fringe.link_nodes(K, k); a = [i for i, fl in ln if not fl & 0x8000]; b = [i for i, fl in ln if fl & 0x8000]
                if not a or not b: continue
                pa = fringe.node_pos(K, a[0]); pts = [pa] + fringe.shape_pts(K, k, pa) + [fringe.node_pos(K, b[0])]
                cl.append((pts, l[0] & 7, bool(l[1] & 0x40), l[2]))
        if not cl: continue
        xs = [p[0] for c in cl for p in c[0]]; ys = [p[1] for c in cl for p in c[0]]
        osm = load_region(celldir, (min(xs), min(ys), max(xs), max(ys)))
        grid = collections.defaultdict(list)
        for w in osm['ways']:
            ps = [osm['nodes'][i] for i in w['nodes'] if i in osm['nodes']]
            for p, q in zip(ps, ps[1:]):
                for gx in range(int(min(p[0], q[0]) / 0.001) - 1, int(max(p[0], q[0]) / 0.001) + 2):
                    for gy in range(int(min(p[1], q[1]) / 0.001) - 1, int(max(p[1], q[1]) / 0.001) + 2): grid[(gx, gy)].append((p, q, w['tags']))
        got = 0
        for pts, c, u, f2 in cl:
            m = len(pts) // 2; a, b = (pts[m - 1], pts[m]) if len(pts) > 2 else (pts[0], pts[1])
            mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2); h0 = heading(a, b)
            best = None
            for p, q, t in grid.get((int(mid[0] / 0.001), int(mid[1] / 0.001)), ()):
                dd = fringe.seg_dist(mid, p, q)
                if dd < 10 and abs((heading(p, q) - h0 + 90) % 180 - 90) < 20 and (best is None or dd < best[0]): best = (dd, t)
            if not best: continue
            t = best[1]; hw = t.get('highway'); ref = re.match(r'[A-Z]+', t.get('ref', '') or '')
            key = hw; key2 = '%s %s' % (hw, ref.group(0) if ref else '-')
            for kk in (key, key2):
                tab[kk][c] += f2; urb[kk][u] += f2
            got += 1
        done += 1
        print(f'main {f}:{h["P"]} ({lon:.2f}, {lat:.2f}): card links {len(cl)}, paired {got}', flush=True)
    print()
    for kk in sorted(tab, key=lambda k: -sum(tab[k].values())):
        tot = sum(tab[kk].values())
        if tot < 2000: continue
        dist = ' '.join(f'c{c}:{100 * v / tot:.0f}%' for c, v in sorted(tab[kk].items()) if v / tot >= 0.03)
        print(f'{kk:28s} len {tot * 2.389 / 1000:7.0f} km  {dist:40s} urban {100 * urb[kk][True] / tot:3.0f}%')


if __name__ == '__main__':
    main(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 12, int(sys.argv[3]) if len(sys.argv) > 3 else 1)
