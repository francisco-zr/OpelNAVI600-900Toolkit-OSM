"""Routes on generated road data: emulated radio vs a reference router on the same generated graph.

python gen_route_test.py <gen dir> <n trips> [seed]
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, math, pickle, random, heapq, collections, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_region import heading, metres
GEN = sys.argv[1]
CARD_SPEEDS = [(100, 110), (50, 80), (40, 70), (30, 50), (20, 40), (13, 25), (5, 10), (5, 10)]
G = pickle.load(open(os.path.join(GEN, 'gen.pkl'), 'rb'))
links = G['links']; num = G['num']
BB = (0.47, 40.76, 0.58, 40.85)        # Tortosa town and surroundings


def speed(l):
    if l['f1'] & 0x800: return None
    return CARD_SPEEDS[l['f0'] & 7][0 if l['f1'] & 0x40 else 1]


def uturn(l):
    c = l['f0'] & 7; urban = l['f1'] & 0x40
    return (100 if c < 3 else 120) if urban else (90 if c < 3 else 100)


by_node = collections.defaultdict(list)
for l in links: by_node[l['a']].append((l['id'], 0)); by_node[l['b']].append((l['id'], 1))


def arm_head(i, e):
    p = links[i]['pts']; return heading(p[0], p[1]) if e == 0 else heading(p[-1], p[-2])


def turn_cost(n, i_in, e_in, i_out, e_out):
    if i_in == i_out: return uturn(links[i_in])
    arms = by_node[n]
    if len(arms) <= 2: return 0
    arrive = (arm_head(i_in, e_in) + 180) % 360
    a = (arm_head(i_out, e_out) - arrive + 540) % 360 - 180
    return 3 if abs(a) < 60 else 5 if a > 0 else 10


def can(l, forward):
    if speed(l) is None: return False
    return not (l['f1'] & (0x20 if forward else 0x10))


def route(i0, it):
    """Dijkstra over (link, forward) states; start link counted fully, destination link half (radio convention)"""
    t = lambda i: links[i]['len'] / (speed(links[i]) / 3.6)
    pq = []; best = {}
    for fw in (True, False):
        if can(links[i0], fw): heapq.heappush(pq, (t(i0), i0, fw, None))
    prev = {}
    while pq:
        c, i, fw, pr = heapq.heappop(pq)
        if (i, fw) in best: continue
        best[(i, fw)] = c; prev[(i, fw)] = pr
        if i == it:
            path = []; s = (i, fw)
            while s: path.append(s); s = prev[s]
            return c - t(it) / 2, path[::-1]
        l = links[i]; n = l['b'] if fw else l['a']; e_in = 1 if fw else 0
        for j, e in by_node[n]:
            fw2 = e == 0
            if not can(links[j], fw2): continue
            heapq.heappush(pq, (c + turn_cost(n, i, e_in, j, e) + t(j), j, fw2, (i, fw)))
    return None, None


def pick(rng, n):
    cand = [l['id'] for l in links if speed(l) and l['f1'] & 0x30 == 0 and all(BB[0] < p[0] < BB[2] and BB[1] < p[1] < BB[3] for p in l['pts'])
            and l['len'] > 30]
    out = []
    while len(out) < n:
        a, b = rng.sample(cand, 2)
        d = metres(links[a]['pts'][0], links[b]['pts'][0])
        if 800 < d < 4000: out.append((a, b))
    return out


def radio(case):
    from exp_modify import run
    over = {f: open(os.path.join(GEN, f), 'rb').read() for f in os.listdir(GEN) if f.endswith('.dat')}
    a, b = case
    la, lb = links[a], links[b]
    ka = (num[a][0][0], num[a][0][1], num[a][1]); kb = (num[b][0][0], num[b][0][1], num[b][1])
    mid = lambda l: l['pts'][len(l['pts']) // 2]
    try:
        rr = run(dict(a=mid(la), b=mid(lb), k0=ka, kt=kb), overrides=over, graph=G['graph'])
        return dict(states=rr['states'], links=rr['links'], summary=rr.get('summary'), elems=[e.hex() for e in rr.get('elems', [])])
    except Exception as e:
        return dict(error=repr(e)[:300])


def key_ids():
    from rcalc_run import block_keys
    return {fp: struct.unpack_from('<I', k, 4)[0] for fp, k in block_keys().items()}


if __name__ == '__main__':
    import multiprocessing as mp
    n = int(sys.argv[2]); rng = random.Random(int(sys.argv[3]) if len(sys.argv) > 3 else 1)
    cases = pick(rng, n); kid = key_ids()
    with mp.Pool(2) as p: res = p.map(radio, cases)
    out = []; same = 0; ok_runs = 0
    for (a, b), r in zip(cases, res):
        c, path = route(a, b)
        mine = [(kid.get(num[i][0]), num[i][1]) for i, fw in path] if path else []
        rl = [(struct.unpack_from('<I', bytes.fromhex(e), 4)[0], struct.unpack_from('<H', bytes.fromhex(e), 0)[0] & 0x7fff) for e in r.get('elems', [])]
        rl = [x for k, x in enumerate(rl) if k == 0 or x != rl[k - 1]]
        st = r.get('states', [])
        good = st and st[-1][0] == 9
        ok_runs += bool(good)
        eq = good and rl == mine
        same += bool(eq)
        mlen = sum(links[i]['len'] for i, fw in path) if path else None
        shared = len(set(rl) & set(mine)) / max(1, len(set(mine)))
        out.append(dict(a=a, b=b, my_cost=c, mine=mine, radio_links=rl, radio=r))
        print(f'{a}->{b}: states {[x[:2] for x in st] or r.get("error")}; radio {len(rl)} links {r.get("summary")}; '
              f'mine {len(mine)} links {mlen and round(mlen)} m cost {c and round(c)}; shared {shared:.0%}; same={eq}', flush=True)
    print(f'radio finished: {ok_runs}/{len(cases)}; same path: {same}/{len(cases)}')
    json.dump(out, open(os.path.join(GEN, 'route_test.json'), 'w'), default=str)
