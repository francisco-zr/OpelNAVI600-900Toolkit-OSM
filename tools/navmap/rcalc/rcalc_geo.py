"""Resolve the radio's route (link numbers local to each road block) into blocks of my graph by
connectivity, then compare it with my router geometrically."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, pickle, math, collections, struct
from routers import overlap
GRAPH = os.path.join(navpaths.ROUTE_OUT, 'card_graph.pkl')
g = pickle.load(open(GRAPH, 'rb'))
L, pos = g['links'], g['pos']
by_idx = collections.defaultdict(list)
for k in L: by_idx[k[2]].append(k)


def ends(k, rev):
    l = L[k]; a, b = pos[l['a']], pos[l['b']]
    return (b, a) if rev else (a, b)


def dist(p, q):
    return math.hypot((p[0] - q[0]) * math.cos(math.radians(p[1])), p[1] - q[1]) * 111e3


def resolve(radio, first_key):
    keys = [first_key]
    for idx, rev in radio[1:]:
        prev_end = ends(keys[-1], radio[len(keys) - 1][1])[1]
        cands = [(dist(prev_end, ends(k, rev)[0]), k) for k in by_idx[idx]]
        d, k = min(cands) if cands else (1e9, None)
        if d > 5: return keys, f'no connected block for link {idx} (best {d:.0f} m)'
        keys.append(k)
    return keys, None


def geo(keys, dirs):
    out = []; length = 0
    for k, rev in zip(keys, dirs):
        l = L[k]; sh = l['shape'] or [pos[l['a']], pos[l['b']]]
        out += sh[::-1] if rev else sh; length += l['len']
    return out, length


if __name__ == '__main__':
    r = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', 'compare.json')))
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from rcalc_compare import PAIRS
    from routers import Card
    card = Card(); card.connect(PAIRS[1][1])
    rows = []
    for i, x in enumerate(r):
        if 'error' in x: print(i, x['name'], 'ERROR'); continue
        name, a, b = PAIRS[i]
        rc = card.route(a, b)
        mine_keys = [k for k, _ in rc['path']]; mine_dirs = [bool(d) for _, d in rc['path']]
        from rcalc_run import nearest_link
        start = nearest_link(g, a)[1]   # the link the radio was given as start
        keys, err = resolve([tuple(t) for t in x['radio']], start)
        if err: print(f'{i:2d} {name:50s} {err}'); continue
        rdirs = [t[1] for t in x['radio']]
        same = keys == mine_keys and rdirs == mine_dirs
        g_r, len_r = geo(keys, rdirs); g_m, len_m = geo(mine_keys, mine_dirs)
        ov = min(overlap(g_r, g_m), overlap(g_m, g_r))
        rows.append(dict(i=i, name=name, same=same, len_radio=len_r, len_mine=len_m, overlap=ov))
        print(f'{i:2d} {name:50s} {"IGUAL" if same else "distinta":8s} radio {len_r:6.0f} m, mía {len_m:6.0f} m, coincidencia {ov:5.0%}')
    json.dump(rows, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', 'compare_geo.json'), 'w'), ensure_ascii=False, indent=1)


# ---- resolution by the element's own start coordinates (handles level changes) ----
MAIN = pickle.load(open(os.path.join(navpaths.ROUTE_OUT, 'main_links.pkl'), 'rb'))
main_by_idx = collections.defaultdict(list)
for k in MAIN: main_by_idx[k[2]].append(k)
K32 = 360 / 2 ** 32


def link_info(k):
    """(start, end, shape, length, level) of a detail-graph or main-road link."""
    if k in MAIN:
        m = MAIN[k]; return m['pa'], m['pb'], m['shape'] or [m['pa'], m['pb']], m['len'], 1
    l = L[k]; return pos[l['a']], pos[l['b']], l['shape'] or [pos[l['a']], pos[l['b']]], l['len'], 0


def resolve_elems(elems):
    """elements (0x74 bytes) -> [(key, reverse, level)] ; level-change markers (+4 == 0) are skipped."""
    out, bad = [], []; prev = None
    for i, e in enumerate(elems):
        lnk, = struct.unpack_from('<H', e); idx, rev = lnk & 0x7fff, bool(lnk & 0x8000)
        if struct.unpack_from('<I', e, 4)[0] == 0: prev = None; continue          # level change marker
        lon, lat = struct.unpack_from('<ii', e, 0x24); p = (lon * K32, lat * K32)
        best = (1e9, None)
        for k in by_idx[idx] + main_by_idx[idx]:
            a, b, sh, ln, lv = link_info(k)
            d = dist(p, a if rev else b)   # +0x24 = end point in travel direction
            if d > 10: continue
            # several links can share the end point: prefer the one starting where the previous ended
            score = d + (0 if prev is None or dist(prev, b if rev else a) < 10 else 1000)
            if score < best[0]: best = (score, k)
        if best[1] is None: bad.append((i, idx)); prev = None; continue
        out.append((best[1], rev, 1 if best[1] in MAIN else 0)); prev = p
    return out, bad


def geo2(seq):
    pts, length = [], 0
    for k, rev, lv in seq:
        a, b, sh, ln, _ = link_info(k)
        pts += sh[::-1] if rev else sh; length += ln
    return pts, length
