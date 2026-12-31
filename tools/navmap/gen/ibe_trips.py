"""Emulated trips on a finished (or partly finished) region tree, between places given by coordinates.

python ibe_trips.py "NAME:LON,LAT>NAME:LON,LAT" ...       (OPELNAVI_RNW = the tree, e.g. WORK/tree/.../IBE)

The start and destination links are found on the tree itself: the nearest own link (car class) to each place in
the detail blocks around it. Blocks are known by their page, which relink.py may change, so nothing from the
generator's own records is used. Prints the radio's states, report codes and route summary for each trip. Use
public places (stations, town halls) only.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, math, pickle, re, time
from rnwdec2 import all_blocks
from blockmodel import parse
import fringe

U = 2 ** 32 / 360


def index(rnw):
    """[(lon, lat, file, page)] of the detail blocks (links, no child list), cached next to the tree"""
    cp = os.path.join(os.path.dirname(rnw.rstrip('/')), '.ibe_trips_index.pkl')
    stamp = max(os.path.getmtime(os.path.join(rnw, f)) for f in os.listdir(rnw) if f.startswith('nav'))
    if os.path.exists(cp):
        st, idx = pickle.load(open(cp, 'rb'))
        if st == stamp: return idx
    idx = []
    for f in sorted(os.listdir(rnw)):
        if not f.startswith('nav') or f in ('nav_root.dat', 'nav00001.dat'): continue
        d, hs = all_blocks(f)
        for h in hs:
            if 5 in h['secs'] and 2 not in h['secs']:
                lon, lat = struct.unpack_from('<ii', d, h['P'] + 8)
                idx.append((lon / U, lat / U, f, h['P']))
    pickle.dump((stamp, idx), open(cp, 'wb'))
    return idx


def metres(a, b):
    k = math.cos(math.radians((a[1] + b[1]) / 2))
    return math.hypot((a[0] - b[0]) * k, a[1] - b[1]) * 111319.5


def nearest_link(idx, p, rnw):
    best = None
    near = sorted(idx, key=lambda e: metres(p, e[:2]))[:6]
    for lon, lat, f, P in near:
        d = open(os.path.join(rnw, f), 'rb').read()
        M = parse(d[P:P + 0x10000])
        for k, l in enumerate(M['s5'], 1):
            # own links, car classes, open to cars, not inside a junction (f1 bit 1: an end there gets no route,
            # see procnav_emu_README.md)
            if l[0] >> 13 or (l[0] & 7) >= 6 or l[1] & 0x800 or l[1] & 2: continue
            ln = fringe.link_nodes(M, k)
            a = [i for i, fl in ln if not fl & 0x8000]; b = [i for i, fl in ln if fl & 0x8000]
            if not a or not b: continue
            pa = fringe.node_pos(M, a[0]); pts = [pa] + fringe.shape_pts(M, k, pa) + [fringe.node_pos(M, b[0])]
            dd = min(fringe.seg_dist(p, x, y) for x, y in zip(pts, pts[1:]))
            if best is None or dd < best[0]: best = (dd, (f, P, k), pts[len(pts) // 2])
    return best


def trip(idx, rnw, A, B):
    from exp_modify import run
    ea, eb = nearest_link(idx, A, rnw), nearest_link(idx, B, rnw)
    over = {f: open(os.path.join(rnw, f), 'rb').read() for f in {ea[1][0], eb[1][0]}}
    t0 = time.time()
    rr = run(dict(a=ea[2], b=eb[2], k0=ea[1], kt=eb[1]), overrides=over, graph={'links': {}, 'pos': {}})
    if os.environ.get('TRIP_DUMP'):
        pickle.dump(dict(route=rr.get('route'), elems=rr.get('elems')), open(os.environ['TRIP_DUMP'], 'wb'))
    return dict(start=ea[1], dest=eb[1], snap_m=(round(ea[0]), round(eb[0])), states=[s[:2] for s in rr['states']],
                summary=rr.get('summary'), links=len(rr.get('links') or []), secs=round(time.time() - t0),
                codes=sorted(set(re.findall(r'0x2[0-9a-f]{7}', rr.get('text', '')))),
                # RouteStatus (0x327a70) checks that the route has decision points for guidance
                guidance_dp='NO DP for guidance' not in rr.get('text', ''))


if __name__ == '__main__':
    rnw = navpaths.RNW; idx = index(rnw); print('detail blocks', len(idx), flush=True)
    for arg in sys.argv[1:]:
        a, b = arg.split('>')
        na, pa = a.split(':'); nb, pb = b.split(':')
        A = tuple(map(float, pa.split(','))); B = tuple(map(float, pb.split(',')))
        try: r = trip(idx, rnw, A, B)
        except Exception as e: r = dict(error=repr(e)[:200])
        print(f'{na} -> {nb}:', r, flush=True)
