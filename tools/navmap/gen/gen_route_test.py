"""Routes on generated road data: emulated radio vs a reference router on the same generated graph.

python gen_route_test.py <gen dir> <n trips> [seed]        run new trips (EMU_PROCS processes, default from free memory)
python gen_route_test.py <gen dir> --report [file.json]    compare again the trips stored in route_test.json

Both sides use the length the radio sees: f2 × LEN_UNIT (2.39 m units). Route length is counted like the radio's
summary: the start link whole and the destination link half.
"""
import math, os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, re, json, math, pickle, random, heapq, collections, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_region import heading, metres, LEN_UNIT
import radio_settings
GEN = sys.argv[1]
CARD_SPEEDS = [(100, 110), (50, 80), (40, 70), (30, 50), (20, 40), (13, 25), (5, 10), (5, 10)]
G = pickle.load(open(os.path.join(GEN, 'gen.pkl'), 'rb'))
links = G['links']; num = G['num']
BB = (0.47, 40.76, 0.58, 40.85)        # Tortosa town and surroundings
if os.environ.get('TRIP_BB'): BB = tuple(map(float, os.environ['TRIP_BB'].split(',')))
elif not any(BB[0] < l['pts'][0][0] < BB[2] and BB[1] < l['pts'][0][1] < BB[3] for l in links):
    # another area (a chunk of gen_iberia.py): trips in the middle of its links, away from its borders
    import random as _r
    _p = sorted(l['pts'][0] for l in _r.Random(0).sample(links, min(len(links), 4000)))
    _xs = sorted(p[0] for p in _p); _ys = sorted(p[1] for p in _p); _q = lambda v, f: v[int(f * (len(v) - 1))]
    BB = (_q(_xs, 0.2), _q(_ys, 0.2), _q(_xs, 0.8), _q(_ys, 0.8))
K32 = 360 / 2 ** 32


def speed(l):
    if l['f1'] & 0x800: return None
    return CARD_SPEEDS[l['f0'] & 7][0 if l['f1'] & 0x40 else 1]


UTURN = radio_settings.uturn_table()


def uturn(l): return radio_settings.uturn_cost(l['f0'], l['f1'], UTURN)


BANS = {n: set(v) for n, v in G.get('bans', {}).items()}   # node -> {(link in, end, link out, end)} written as 0x77
COPIES = {i: set(map(tuple, v)) for i, v in G.get('copies', {}).items()}   # link -> blocks holding a copy (halo)
if 'bans' not in G: print('note: gen.pkl without turn bans (generated before they were stored); routing ignores them')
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


# For travel time the radio takes the earth as 40,000 km round: one f2 unit is 256 * 4e7 / 2^32 = 2.3842 m there,
# not the 2.3887 m of the length summary. Each link's time is rounded to whole seconds before the turn is added.
LEN_TIME = 256 * 40_000_000 / 2 ** 32


def link_time(i):
    return links[i]['f2'] * LEN_TIME / (speed(links[i]) / 3.6)


def link_cost(i):
    """whole seconds, as the radio adds them"""
    return math.floor(link_time(i) + 0.5)


def dest_cost(i):
    """the destination link counts half: its whole seconds halved, rounded down"""
    return link_cost(i) // 2


def path_cost(path):
    """the radio's time for a path [(link, forward)]: start link whole, turns, destination link half"""
    c = link_cost(path[0][0])
    for (i, fw), (j, fw2) in zip(path, path[1:]):
        n = links[i]['b'] if fw else links[i]['a']
        c += turn_cost(n, i, 1 if fw else 0, j, 0 if fw2 else 1) + link_cost(j)
    return c - link_cost(path[-1][0]) + dest_cost(path[-1][0])


# The radio's search compares two ways to a link first by a count of crossings and only then by cost (0x2a266c):
# the fewer crossings, the better, whatever the cost. The search core (0x2f9200-0x2f9420) counts, capped at 3,
# the steps between a restricted link (f1 bits 10-11: service road, pedestrian street; or a restricting attribute)
# and an unrestricted one, and, between links of the same kind, the steps into or out of class 7. So the radio
# does not leave the streets for a service road and come back, even where that is faster.
LEXI = os.environ.get('LEXI') != '0'


def crossing(i, j):
    a, b = links[i], links[j]
    if a['f1'] & 0xc00 != b['f1'] & 0xc00: return 1
    return 1 if (a['f0'] & 7 == 7) != (b['f0'] & 7 == 7) else 0


def in_chain(state, link, prev):
    while state:
        if state[0] == link: return True
        state = prev.get(state)
    return False


def route(i0, it, d0=None, blocks=None):
    """Dijkstra over (link, forward) states; start link counted fully, destination link half (radio convention).
    d0: start direction (True = forward), None = either.
    blocks: detail blocks (file, page) the radio loaded; links elsewhere are not used.
    As in the radio, a route does not use a link twice, except to turn round at once on the same link: on the
    generated Tortosa data the flat search took two such loops (out along a road, round a service road, back
    along it) and the radio did not."""
    pq = []; best = {}
    for fw in (True, False):
        if d0 is not None and fw != d0: continue
        if can(links[i0], fw): heapq.heappush(pq, (0, link_cost(i0), i0, fw, None))
    prev = {}
    while pq:
        x, c, i, fw, pr = heapq.heappop(pq)
        if (i, fw) in best: continue
        best[(i, fw)] = c; prev[(i, fw)] = pr
        if i == it:
            path = []; s = (i, fw)
            while s: path.append(s); s = prev[s]
            return c - link_cost(it) + dest_cost(it), path[::-1]
        l = links[i]; n = l['b'] if fw else l['a']; e_in = 1 if fw else 0
        for j, e in by_node[n]:
            fw2 = e == 0
            if not can(links[j], fw2): continue
            if (i, e_in, j, e) in BANS.get(n, ()): continue
            if blocks is not None and links[j]['blk'] not in blocks and not any(c in blocks for c in COPIES.get(j, ())): continue
            if j != i and in_chain((i, fw), j, prev): continue
            heapq.heappush(pq, (min(3, x + crossing(i, j)) if LEXI else 0, c + turn_cost(n, i, e_in, j, e) + link_cost(j), j, fw2, (i, fw)))
    return None, None


def path_units(path):
    """route length in f2 units as the radio's summary counts it: destination link half"""
    if not path: return None
    return sum(links[i]['f2'] for i, fw in path[:-1]) + links[path[-1][0]]['f2'] // 2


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
    box = {}
    def setup(emu, pr, res): box['pr'] = pr
    try:
        rr = run(dict(a=mid(la), b=mid(lb), k0=ka, kt=kb), overrides=over, graph=G['graph'], setup=setup)
        blocks = sorted([f, p] for f, p, slot, n in box['pr'].r.loaded.values())
        return dict(states=rr['states'], links=rr['links'], summary=rr.get('summary'), elems=[e.hex() for e in rr.get('elems', [])],
                    blocks=blocks, codes=sorted(set(re.findall(r'0x2[0-9a-f]{7}', rr.get('text', '')))))
    except Exception as e:
        return dict(error=repr(e)[:300])


# ---------------------------------------------------------------- radio elements -> generated links
by_no = collections.defaultdict(list)
for _i, (_bk, _k) in num.items(): by_no[_k].append(_i)


def resolve(route_elems):
    """[(link id, forward)] of the radio's route elements, by link number and end point (+0x24, the end in the
    direction of travel); among links ending there, the one starting where the previous element ended.
    Unresolved elements give (None, (link number, reverse))."""
    out = []; prev = None
    for e in route_elems:
        lnk, = struct.unpack_from('<H', e); no, rev = lnk & 0x7fff, bool(lnk & 0x8000)
        lon, lat = struct.unpack_from('<ii', e, 0x24); p = (lon * K32, lat * K32)
        best = (1e9, None)
        for i in by_no[no]:
            pts = links[i]['pts']; end, start = (pts[0], pts[-1]) if rev else (pts[-1], pts[0])
            d = metres(p, end)
            if d > 10: continue
            score = d + (0 if prev is None or metres(prev, start) < 10 else 1000)
            if score < best[0]: best = (score, i)
        out.append((best[1], not rev) if best[1] is not None else (None, (no, rev)))
        prev = p
    return out


def compare(case, r):
    """one stored trip -> report row"""
    from route_list import route_chain
    a, b = case
    # the radio reports the pages it loaded; blocks the generator moved (relink.py) are known by their card page here
    unmove = {(f, p2): (f, p1) for (f, p1), p2 in G.get('moves', {}).items()}
    blocks = ({tuple(x) for x in r['blocks']} | {unmove[tuple(x)] for x in r['blocks'] if tuple(x) in unmove}) if r.get('blocks') else None   # older runs did not store them
    c, path = route(a, b, blocks=blocks)
    mine = [(i, fw) for i, fw in path] if path else []
    fc, fpath = route(a, b) if blocks else (c, path)                       # flat: every block
    st = [tuple(x) for x in r.get('states', [])]
    good = bool(st) and tuple(st[-1][:2]) == (9, 9)          # state 9 finished; (9, 6) = no route
    summ = r.get('summary') or {}
    elems = route_chain([bytes.fromhex(e) for e in r.get('elems', [])], summ) if good else []
    rl = resolve(elems)
    if len(rl) > 1 and rl[-1] == rl[-2]: rl = rl[:-1]          # last element: destination point on the final link
    unresolved = sum(1 for i, _ in rl if i is None)
    radio_units = summ.get('elem_length'); radio_res = summ.get('resistance')
    # the radio's own path, costed and measured on the generated graph
    rpath = [(i, fw) for i, fw in rl] if rl and not unresolved else None
    same = good and rl == mine
    radio_path_time = path_cost(rpath) if rpath else None
    tie = good and not same and c is not None and radio_path_time == c   # another route of the same cost
    shared = len(set(rl) & set(mine)) / max(1, len(set(mine))) if good else 0.0
    return dict(a=a, b=b, states=st, good=good, same=same, shared=shared, unresolved=unresolved,
                radio_n=len(rl), radio_units=radio_units, radio_time=radio_res,
                radio_path_units=path_units(rpath) if rpath else None, radio_path_time=radio_path_time, tie=tie,
                mine_n=len(mine), mine_units=path_units(path), mine_time=c,
                mine=mine, radio_links=rl, error=r.get('error'), on_blocks=blocks is not None, codes=r.get('codes'),
                flat_time=fc, flat_same=fpath == path)


def fmt(x):
    if x['error']: return f"{x['a']}->{x['b']}: ERROR {x['error']}"
    if not x['good']:
        return f"{x['a']}->{x['b']}: radio no route (states {[s[:2] for s in x['states']]}{', codes ' + ' '.join(x['codes']) if x.get('codes') else ''}); mine " + \
               ('no route' if x['mine_time'] is None else f"{x['mine_n']} links {x['mine_time']:.0f} s")
    m = lambda u: f'{u * LEN_UNIT:.0f} m' if u is not None else '-'
    if x['mine_time'] is None:
        return (f"{x['a']}->{x['b']}: radio {x['radio_n']} links {x['radio_time']} s {x['radio_units']} u; mine no route"
                + ('' if not x['on_blocks'] else ' on the blocks the radio loaded, ' + ('none flat either' if x['flat_time'] is None else f"flat {x['flat_time']:.1f} s")))
    dl = f"{x['radio_units'] - x['mine_units']:+.1f} u" if x['mine_units'] is not None and x['radio_units'] is not None else ''
    s = (f"{x['a']}->{x['b']}: {'SAME' if x['same'] else 'TIE' if x['tie'] else 'DIFF'} | radio {x['radio_n']} links {x['radio_time']} s "
         f"{x['radio_units']} u ({m(x['radio_units'])}) | mine {x['mine_n']} links "
         f"{x['mine_time']:.1f} s {x['mine_units']} u ({m(x['mine_units'])}) | length diff {dl}")
    if not x['same']:
        s += f" | shared {x['shared']:.0%}"
        if x['radio_path_units'] is not None:
            s += f"; radio path on my graph {x['radio_path_time']} s {x['radio_path_units']} u"
        if x['unresolved']: s += f"; {x['unresolved']} radio elements unresolved"
    if x['on_blocks'] and not x['flat_same']:
        ft = 'no route' if x['flat_time'] is None else f"{x['flat_time']:.1f} s"
        s += f' | flat (all blocks): {ft}'
    return s


def report(rows):
    good = [x for x in rows if x['good']]
    print(f"radio finished: {len(good)}/{len(rows)}; same path: {sum(x['same'] for x in good)}/{len(good)}; "
          f"other path of the same cost: {sum(x['tie'] for x in good)}")
    rp = [x for x in good if x['radio_path_time'] is not None]
    if rp: print(f"radio time = its own path costed here: {sum(x['radio_path_time'] == x['radio_time'] for x in rp)}/{len(rp)}")
    both = [x for x in good if x['mine_time'] is not None]
    if both:
        dt = [x['radio_time'] - x['mine_time'] for x in both]
        du = [x['radio_units'] - x['mine_units'] for x in both if x['same']]
        print(f"time radio - mine: {min(dt):+.1f} .. {max(dt):+.1f} s")
        if du: print(f"length radio - mine on identical paths: {min(du):+.1f} .. {max(du):+.1f} units (1 unit = {LEN_UNIT:.3f} m)")
    nr = [x for x in rows if not x['good'] and not x['error']]
    if nr: print(f"no radio route: {len(nr)}, of which mine also none: {sum(1 for x in nr if x['mine_time'] is None)}")


if __name__ == '__main__':
    if sys.argv[2] == '--report':
        f = sys.argv[3] if len(sys.argv) > 3 else os.path.join(GEN, 'route_test.json')
        stored = json.load(open(f))
        rows = [compare((x['a'], x['b']), x['radio']) for x in stored]
        for x in rows: print(fmt(x))
        report(rows); sys.exit()
    import multiprocessing as mp
    n = int(sys.argv[2]); rng = random.Random(int(sys.argv[3]) if len(sys.argv) > 3 else 1)
    cases = pick(rng, n)
    if os.environ.get('CASES'):                 # given trips instead: "a:b,a:b" by link id
        cases = [tuple(map(int, c.split(':'))) for c in os.environ['CASES'].split(',')]; n = len(cases)
    procs = min(navpaths.emu_procs(), n)
    print(f'{n} trips, {procs} processes', flush=True)
    out = []; rows = []
    with mp.Pool(procs) as p:
        for case, r in zip(cases, p.imap(radio, cases)):
            x = compare(case, r); rows.append(x); print(fmt(x), flush=True)
            out.append(dict(a=case[0], b=case[1], my_cost=x['mine_time'], mine=x['mine'], radio_links=x['radio_links'], radio=r))
    report(rows)
    json.dump(out, open(os.path.join(GEN, 'route_test.json'), 'w'), default=str)
