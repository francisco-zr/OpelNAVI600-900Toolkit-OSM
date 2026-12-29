"""Small parallel batches of emulated radio routes vs my router.
cases: list of dict(name, a, b, k0=None, kt=None). Output: out/<name>.json with elements and my path."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, pickle, random, time, math, multiprocessing as mp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
FILES = ('nav29317.dat', 'nav29367.dat', 'nav29090.dat')
_w = {}


def _init():
    from rcalc_run import block_keys, GRAPH
    from routers import Card
    _w['g'] = pickle.load(open(GRAPH, 'rb')); _w['keys'] = block_keys()
    c = Card(); c.connect(navpaths.ORIGIN); _w['card'] = c


def _run(case):
    from rcalc_run import radio_route
    t = time.time(); c = _w['card']
    k0 = tuple(case['k0']) if case.get('k0') else None; kt = tuple(case['kt']) if case.get('kt') else None
    out = dict(case)
    try:
        rc = c.route(case['a'], case['b'], k0, kt)
        if not rc: out['error'] = 'my router: no route'; return out
        path = rc['path']
        rr = radio_route(_w['g'], _w['keys'], case['a'], case['b'], start_dir=bool(path[0][1]), links=(path[0][0], path[-1][0]))
        out.update(path=[[list(k), int(d)] for k, d in path], my_time=rc['time'], my_len=rc['length'],
                   elems=[e.hex() for e in rr.get('elems', [])], states=rr['states'], secs=time.time() - t)
    except Exception as ex:
        import traceback
        out.update(error=repr(ex), tb=traceback.format_exc()[-1200:])
    return out


def run(cases, name, workers=3):
    fn = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', name + '.json')
    res = []
    with mp.Pool(workers, initializer=_init) as pool:
        for r in pool.imap_unordered(_run, cases):
            res.append(r); json.dump(res, open(fn, 'w'), ensure_ascii=False)
            print(f"  {r['name']:40s} {'ERROR ' + r['error'] if 'error' in r else 'ok'} ({r.get('secs', 0):.0f} s)", flush=True)
    return res


def bit7_cases(n_each=2, seed=1):
    """Short trips whose last turn is a bit-7 turn into a service road: start on the incoming link,
    destination on the outgoing link."""
    from routers import Card
    c = Card(); c.connect(navpaths.ORIGIN)
    g = pickle.load(open(os.path.join(navpaths.ROUTE_OUT, 'card_graph.pkl'), 'rb'))
    odd = pickle.load(open(os.path.join(navpaths.ROUTE_OUT, 'turn_bit7.pkl'), 'rb'))
    random.Random(seed).shuffle(odd)
    picked = {152: [], 155: []}; seen = set()
    for nid, a, b, v, fl in odd:
        if v not in picked or len(picked[v]) >= n_each or nid in seen or nid[0] not in FILES: continue
        arms = c.arms[nid]; raw = g['arms'][nid]
        ka, kb = arms[a], arms[b]
        if ka not in c.ok or kb not in c.ok or ka == kb: continue
        da = 0 if raw[a][1] == 1 else 1; db = 0 if raw[b][1] == 0 else 1
        if not (c.L[ka]['fwd'] if da == 0 else c.L[ka]['bwd']) or not (c.L[kb]['fwd'] if db == 0 else c.L[kb]['bwd']): continue
        if (a, b) in g['bans'].get(nid, set()): continue
        mid = lambda k: tuple(map(lambda v: sum(v) / 2, zip(*(c.L[k]['shape'] or [c.pos[c.L[k]['a']], c.pos[c.L[k]['b']]])[0:1] * 0 + [c.pos[c.L[k]['a']], c.pos[c.L[k]['b']]])))
        seen.add(nid)
        picked[v].append(dict(name=f'bit7 {v} {nid[0][3:8]}/{nid[1]}/{nid[2]} {a}->{b}', a=mid(ka), b=mid(kb), k0=list(ka), kt=list(kb), turn=[list(nid), a, b, v, fl]))
    return picked[152] + picked[155]


def random_cases(n=4, seed=7, lo=1000, hi=3000):
    from routers import Card
    c = Card(); c.connect(navpaths.ORIGIN)
    ks = sorted(k for k in c.ok if k[0] in FILES and c.L[k]['cls'] & 7 <= 5)
    rnd = random.Random(seed); out = []
    while len(out) < n:
        k0, kt = rnd.choice(ks), rnd.choice(ks)
        a, b = c.pos[c.L[k0]['a']], c.pos[c.L[kt]['b']]
        d = math.hypot((a[0] - b[0]) * math.cos(math.radians(a[1])), a[1] - b[1]) * 111e3
        if lo <= d <= hi:
            out.append(dict(name=f'random {len(out)} ({d / 1000:.1f} km)', a=a, b=b, k0=list(k0), kt=list(kt)))
    return out


if __name__ == '__main__':
    name = sys.argv[1] if len(sys.argv) > 1 else 'batch_small'
    cases = bit7_cases() + random_cases()
    print(len(cases), 'cases'); t = time.time()
    run(cases, name)
    print(f'done in {time.time() - t:.0f} s')
