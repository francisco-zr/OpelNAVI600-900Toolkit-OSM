"""Long trips from the default origin (navpaths.ORIGIN) to town centres around the regenerated area, emulated on the
original map and on a generated set. They load level-1 main blocks and the blocks around the regenerated ones,
which the short trips of gen_route_test.py do not reach.

python3 gen_long_test.py out/rnw_v7 [--gen-only]
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, pickle, re, multiprocessing as mp
PLACES = {  # town halls / stations (public places)
    'Amposta ajuntament': (0.5810, 40.7110), 'Sant Carles ajuntament': (0.5930, 40.6180),
    'Ulldecona ajuntament': (0.4475, 40.5970), 'El Perello ajuntament': (0.7130, 40.8750),
    "L'Ametlla de Mar estacio": (0.7990, 40.8870), "Mora d'Ebre ajuntament": (0.6430, 41.0920)}
def merged(GEN):
    """the original routing graph, with the regenerated blocks replaced by the generated ones"""
    from rcalc_run import GRAPH
    g0 = pickle.load(open(GRAPH, 'rb')); G = pickle.load(open(os.path.join(GEN, 'gen.pkl'), 'rb'))
    regen = set(map(tuple, G['inset'])) | set(map(tuple, G['mains']))
    mv = G.get('moves', {})   # blocks written at another page (relink.py)
    mvk = lambda k: (k[0], mv.get((k[0], k[1]), k[1]), *k[2:])
    g = dict(links={mvk(k): v for k, v in g0['links'].items() if (k[0], k[1]) not in regen},
             pos=dict(g0['pos']), alias={k: v for k, v in g0.get('alias', {}).items() if (k[0], k[1]) not in regen})
    for k in g0:
        if k not in g: g[k] = g0[k]
    g['links'].update({k: dict(v) for k, v in G['graph']['links'].items()}); g['pos'].update(G['graph']['pos']); g['alias'].update(G['graph'].get('alias', {}))
    # the generated graph marks no link drivable (speed None): nearest_link would skip the regenerated area
    for i, ((f, P), k) in G['num'].items():
        l = G['links'][i]; e = g['links'].get((f, P, k))
        if e is not None and not l['f1'] & 0x800 and l['f1'] & 0x30 != 0x30: e['speed'] = 1
    return g
def one(job):
    which, name, GEN = job
    from exp_modify import run
    import rdb_emu
    if which == 'gen':
        over = {f: open(os.path.join(GEN, f), 'rb').read() for f in os.listdir(GEN) if f.endswith('.dat')}
        g = merged(GEN)
    else: over = None; g = None
    try:
        rr = run(dict(a=navpaths.ORIGIN, b=PLACES[name], k0=None, kt=None), overrides=over, graph=g)
    except Exception as e: return which, name, 'ERROR ' + repr(e)[:150]
    st = [s[:2] for s in rr['states']]; errs = sorted({hex(s[2]) for s in rr['states'] if len(s) > 2 and s[2]})
    codes = sorted(set(re.findall(r'0x2[0-9a-f]{7}', rr.get('text', ''))))
    sm = rr.get('summary') or {}
    return which, name, f"states {st} errs {errs} codes {codes} time {sm.get('resistance')} s length {sm.get('elem_length')} u loaded {rr.get('loaded')}"
if __name__ == '__main__':
    GEN = sys.argv[1]
    jobs = [(w, n, GEN) for n in PLACES for w in (('gen',) if '--gen-only' in sys.argv else ('orig', 'gen'))]
    with mp.Pool(min(navpaths.emu_procs(), len(jobs))) as p:
        for w, n, s in p.imap_unordered(one, jobs): print(f'{n:28s} {w:4s} {s}', flush=True)
