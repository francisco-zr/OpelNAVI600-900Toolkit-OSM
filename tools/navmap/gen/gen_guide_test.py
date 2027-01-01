"""Guidance on generated road data: the whole emulated chain (route from the vehicle position, route info, map
database, positioning, guidance) on generated blocks, the car moved along the route (rcalc/guide_chain.drive).

python gen_guide_test.py <gen dir> [lon,lat lon,lat]     (default: Estació de Tortosa -> Hospital Verge de la Cinta)

The generated .dat files replace the card's for every reader (route search, map database, positioning). Prints
each step's distance to the next manoeuvre and which guidance properties changed.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, math, pickle
import rdb_emu
from rcalc_run import block_keys
import guide_chain


def use_blocks(gen):
    """Serve the generated .dat files of gen instead of the card's (rdb_emu.Tiles.data, as exp_modify.run does)."""
    over = {f: open(os.path.join(gen, f), 'rb').read() for f in os.listdir(gen) if f.endswith('.dat')}
    orig = rdb_emu.Tiles.data

    def data(s, f):
        if f not in s.cache:
            s.cache[f] = over[f] if f in over else orig(s, f)
        return s.cache[f]
    rdb_emu.Tiles.data = data
    return over


def nearest(G, p):
    """Key (file, page, link number) of the drivable generated link nearest to p (the generated graph carries no
    speeds: drivable = not class-off, f1 bit 11, as gen_route_test's speed())."""
    kx = math.cos(math.radians(p[1])); best = (1e9, None)
    for l in G['links']:
        if l['f1'] & 0x800: continue
        for (x1, y1), (x2, y2) in zip(l['pts'], l['pts'][1:]):
            dx, dy = (x2 - x1) * kx, y2 - y1
            t = max(0, min(1, (((p[0] - x1) * kx) * dx + (p[1] - y1) * dy) / (dx * dx + dy * dy or 1)))
            d = math.hypot((x1 + t * (x2 - x1) - p[0]) * kx, y1 + t * (y2 - y1) - p[1])
            if d < best[0]: best = (d, l['id'])
    (f, pg), no = G['num'][best[1]]
    return (f, pg, no)


if __name__ == '__main__':
    gen = sys.argv[1]
    a, b = guide_chain.A, guide_chain.B
    if len(sys.argv) == 4:
        a, b = (tuple(float(x) for x in v.split(',')) for v in sys.argv[2:4])
    over = use_blocks(gen)
    G = pickle.load(open(os.path.join(gen, 'gen.pkl'), 'rb'))
    links = (nearest(G, a), nearest(G, b)); print('start / destination links', links)
    steps, gd, r = guide_chain.drive(a, b, graph=G['graph'], keys=block_keys(over), links=links)
