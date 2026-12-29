"""Hierarchical router vs radio on all stored trips. Block sets from the radio's state 5 (cached)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, pickle, multiprocessing as mp
BATCHES = ['v2_as_batch', 'batch_small', 'batch_small2', 'batch_long1', 'batch_long2']
import re
def bsfile(name, trip): return f'out/bset_{name}_' + re.sub(r'[^A-Za-z0-9_.-]', '_', trip.replace(' ', '')) + '.pkl'
def _bs(arg):
    name, x = arg; f = bsfile(name, x['name'])
    if os.path.exists(f): return
    from blockset import blockset
    try: bs, _ = blockset(x)
    except Exception as e: bs = {'error': str(e)}
    pickle.dump(bs, open(f, 'wb'))
if __name__ == '__main__':
    todo = [(n, x) for n in BATCHES for x in json.load(open(f'out/{n}.json')) if 'error' not in x and x.get('elems')]
    with mp.Pool(3) as p: p.map(_bs, todo, chunksize=1)
    from routers import Card
    from hier import route_h
    import rcalc_geo as G
    from hier_test_lib import compare
    canon = lambda k: G.g['alias'].get(k, k)
    c = Card(); c.connect(navpaths.ORIGIN)
    tot = dict(h=0, f=0, n=0)
    for n, x in todo:
        bs = pickle.load(open(bsfile(n, x['name']), 'rb'))
        if 'error' in bs: print(n, x['name'], 'blockset error', bs['error']); continue
        det = [k for k, f in bs.get(0, []) if isinstance(k, tuple)]; l1 = [k for k, f in bs.get(1, []) if isinstance(k, tuple)]
        d0 = int(x['path'][0][1]) if x.get('path') else None
        k0 = tuple(x['k0']) if x.get('k0') else c.nearest_link(x['a']); kt = tuple(x['kt']) if x.get('kt') else c.nearest_link(x['b'])
        seq, _ = G.resolve_elems([bytes.fromhex(e) for e in x['elems']])
        if len(seq) > 1 and seq[-1][0] == seq[-2][0]: seq = seq[:-1]
        flat = c.route(x['a'], x['b'], k0, kt, d0=d0)
        h = route_h(c, x['a'], x['b'], k0, kt, d0, det, l1)
        fo = compare([(canon(k), int(d)) for k, d in flat['path']], seq, canon)
        ho = compare([(canon(k), int(d)) for k, d in h['path']], seq, canon) if h else (False, 'no route')
        if h and not ho[0]:   # same physical route through other block copies of the same roads?
            nodes = lambda P: [c.root[c.L[k]['b'] if int(d) == 0 else c.L[k]['a']] for k, d in P]
            R = [(canon(k), int(r)) for k, r, lv in seq]
            if all(lv == 0 for _, _, lv in seq) and nodes(R) == nodes([(canon(k), d) for k, d in h['path']]): ho = (True, 'same nodes')
        tot['n'] += 1; tot['f'] += fo[0]; tot['h'] += ho[0]
        print(f"{n:13} {x['name'][:28]:28} blocks {len(det):3} l1 {len(l1)} | flat {'OK ' if fo[0] else 'DIF'} {flat['time']:7.1f} | hier {'OK ' if ho[0] else 'DIF'} {h['time'] if h else 0:7.1f} | radio l1 {sum(lv == 1 for _, _, lv in seq)}"
              + ('' if ho[0] else f'  [{ho[1][:90]}]'))
    print(tot)
