"""Regenerate whole sub-tiles (main block + its detail blocks) of the road network from OSM.

Keeps the original tiling: block pages, keys (word 0 keeps the original size), header, sections 0/1/2/3/10.
Rebuilds nodes, links, shapes, names, turn matrices, turn bans, block joins and the level-1 network.
Each road is stored once, in the block whose area holds it; roads are cut at block borders and joined
with external links (f0 top bits 111).

python gen_region.py <osm.pkl> <out dir> file:mainpage ...
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, math, struct, pickle, collections, copy, re, time
T0 = time.time()
def log(*a): print(f'[{time.time() - T0:6.0f}s]', *a, flush=True)
from rnwdec2 import all_blocks, nodes, D
from blockmodel import parse, encode

U = 2 ** 32 / 360.0                       # binary angle units per degree
LEN_UNIT = 256 * 40075016.7 / 2 ** 32     # metres per length unit (f2)
CLASS = {'motorway': 0x00, 'motorway_link': 0x11, 'trunk': 0x11, 'trunk_link': 0x33, 'primary': 0x11, 'primary_link': 0x33,
         'secondary': 0x33, 'secondary_link': 0x33, 'tertiary': 0x33, 'tertiary_link': 0x33, 'unclassified': 0x75,
         'residential': 0x75, 'living_street': 0x75, 'road': 0x75, 'service': 0x75, 'track': 0x76, 'pedestrian': 0x75}
L1_CLASSES = {0x00, 0x11, 0x22, 0x33}
CELL = 0.0005


def to_u(lon, lat): return int(round(lon * U)), int(round(lat * U))


def metres(a, b):
    k = math.cos(math.radians((a[1] + b[1]) / 2))
    return math.hypot((a[0] - b[0]) * k, a[1] - b[1]) * 111319.5


def heading(a, b):
    k = math.cos(math.radians((a[1] + b[1]) / 2))
    return math.degrees(math.atan2((b[0] - a[0]) * k, b[1] - a[1])) % 360      # 0 = north, 90 = east


# ---------------------------------------------------------------- original blocks
class Card:
    def __init__(s):
        s.files = {}; s.byhi = {}
        for f in os.listdir(D):
            if f.startswith('nav') and f != 'nav_root.dat':
                with open(os.path.join(D, f), 'rb') as fh: s.byhi[struct.unpack('<I', fh.read(4))[0] >> 16] = f
        s.models = {}

    def file(s, f):
        if f not in s.files:
            d, hs = all_blocks(f); Ps = sorted(h['P'] for h in hs) + [len(d)]
            s.files[f] = (d, {h['P']: h for h in hs}, {P: Ps[i + 1] - P for i, P in enumerate(Ps[:-1])})
        return s.files[f]

    def model(s, f, P):
        if (f, P) not in s.models:
            d, H, span = s.file(f); s.models[(f, P)] = parse(bytes(d[P:P + span[P]]))
        return s.models[(f, P)]

    def key_block(s, key8):
        flags, sid = struct.unpack('<II', key8); return s.byhi.get(sid >> 16), flags >> 12 << 12


def own_points(card, f, P):
    """positions of the end nodes of a block's own links (its area)"""
    d, H, span = card.file(f); h = H[P]
    if 8 not in h['secs'] or 5 not in h['secs']: return []
    M = card.model(f, P); ns = nodes(d, h); pts = []
    ownmax = sum(1 for l in M['s5'] if l[0] >> 13 == 0)
    for i, (b0, b1, nn, ex, lk) in enumerate(M['s4']):
        if any((r & 0x3ff) <= len(M['s5']) and M['s5'][(r & 0x3ff) - 1][0] >> 13 == 0 for r in lk or []): pts.append(ns[i])
    return pts


class Owner:
    """area of each detail block = points nearest to its own nodes (coarse bucket grid + numpy)"""
    G = 0.005

    def __init__(s, samples, ranges=None):
        import numpy as np
        s.np = np; s.pts = samples; s.blocks = list(samples)
        # ranges[blk] = (lon0, lat0, lon1, lat1) a block can address; points outside go to another block
        s.rng = np.array([ranges.get(b, (-999, -999, 999, 999)) if ranges else (-999, -999, 999, 999) for b in s.blocks])
        buckets = collections.defaultdict(list)
        for bi, blk in enumerate(s.blocks):
            for x, y in samples[blk]: buckets[(int(x // s.G), int(y // s.G))].append((x, y, bi))
        s.b = {k: np.array(v) for k, v in buckets.items()}
        s.cache = {}
        s.idx = {b: i for i, b in enumerate(s.blocks)}

    def addresses(s, blk, pts):
        """can block blk store these points (inside its coordinate range)?"""
        if blk not in s.idx: return False
        x0, y0, x1, y1 = s.rng[s.idx[blk]]
        return all(x0 <= x <= x1 and y0 <= y <= y1 for x, y in pts)

    def __call__(s, x, y):
        c = (int(x // CELL), int(y // CELL))
        if c in s.cache: return s.cache[c]
        np = s.np; cx, cy = (c[0] + 0.5) * CELL, (c[1] + 0.5) * CELL
        g = (int(cx // s.G), int(cy // s.G)); best = None
        k = math.cos(math.radians(cy))
        for r in range(0, 7):
            arrs = [s.b[(g[0] + dx, g[1] + dy)] for dx in range(-r, r + 1) for dy in range(-r, r + 1)
                    if max(abs(dx), abs(dy)) == r and (g[0] + dx, g[1] + dy) in s.b]
            for a in arrs:
                d2 = ((a[:, 0] - cx) * k) ** 2 + (a[:, 1] - cy) ** 2
                bi = a[:, 2].astype(int); R = s.rng[bi]
                d2[(cx < R[:, 0]) | (cx > R[:, 2]) | (cy < R[:, 1]) | (cy > R[:, 3])] = np.inf
                i = int(d2.argmin())
                if not np.isfinite(d2[i]): continue
                if best is None or d2[i] < best[0]: best = (float(d2[i]), int(a[i, 2]))
            if best and math.sqrt(best[0]) < r * s.G * k: break
        s.cache[c] = s.blocks[best[1]] if best and math.sqrt(best[0]) < 0.02 else None
        return s.cache[c]


# ---------------------------------------------------------------- OSM graph
def car_ok(t):
    if t.get('access') in ('no', 'private') and t.get('motor_vehicle') not in ('yes', 'destination') and t.get('motorcar') not in ('yes', 'destination'): return False
    if t.get('motor_vehicle') in ('no', 'private') or t.get('motorcar') in ('no', 'private'): return False
    if t.get('highway') == 'service' and t.get('service') in ('parking_aisle', 'driveway', 'drive-through'): return False
    return True


def build_graph(osm, owner, inset):
    """links: list of dict(pts=[(lon,lat)], a=node, b=node, way, tags, blk); nodes: id -> (lon,lat)"""
    use = collections.Counter()
    # only ways that come near the blocks being regenerated
    xs = [p[0] for b in inset for p in owner.pts.get(b, [])]; ys = [p[1] for b in inset for p in owner.pts.get(b, [])]
    bx = (min(xs) - 0.01, min(ys) - 0.01, max(xs) + 0.01, max(ys) + 0.01)
    P0 = osm['nodes']
    ways = [w for w in osm['ways'] if car_ok(w['tags']) and any(bx[0] <= P0[n][0] <= bx[2] and bx[1] <= P0[n][1] <= bx[3] for n in w['nodes'])]
    for w in ways:
        for i, n in enumerate(w['nodes']): use[n] += 1 if 0 < i < len(w['nodes']) - 1 else 2
    pos = dict(osm['nodes']); links = []; nid = [-1]
    def newnode(p):
        nid[0] -= 1; pos[nid[0]] = p; return nid[0]
    for w in ways:
        ns = w['nodes']; seg = [ns[0]]
        for n in ns[1:]:
            seg.append(n)
            if use[n] >= 2 or n == ns[-1]:
                if len(seg) >= 2 and seg[0] != seg[-1] or len(seg) > 2: links += split_at_borders(seg, pos, w, owner, newnode)
                seg = [n]
    out = [l for l in links if l['blk'] in inset]
    return out, pos


def split_at_borders(seg, pos, w, owner, newnode):
    """cut a node sequence where the owning block changes; boundary points become new nodes"""
    pts = [(seg[0], pos[seg[0]])]; res = []; cur = [pts[0]]
    def own(p): return owner(*p)
    o = own(pos[seg[0]])
    for a, b in zip(seg, seg[1:]):
        pa, pb = pos[a], pos[b]; L = metres(pa, pb); n = max(1, int(L / 8))
        prev = pa
        for i in range(1, n + 1):
            t = i / n; p = (pa[0] + (pb[0] - pa[0]) * t, pa[1] + (pb[1] - pa[1]) * t)
            o2 = own(p)
            if o2 != o:
                mid = ((prev[0] + p[0]) / 2, (prev[1] + p[1]) / 2); m = newnode(mid)
                cur.append((m, mid)); res.append((o, cur)); cur = [(m, mid)]; o = o2
            prev = p
        cur.append((b, pb))
    res.append((o, cur))
    res = fold_middles(res, owner, newnode)
    out = []
    for blk, c in res:
        c2 = [c[0]] + [q for q in c[1:-1] if metres(q[1], c[0][1]) > 0.5 and metres(q[1], c[-1][1]) > 0.5] + [c[-1]]
        if len(c2) < 2 or c2[0][0] == c2[-1][0] and len(c2) == 2: continue
        out.append(dict(pts=[q[1] for q in c2], a=c2[0][0], b=c2[-1][0], way=w['id'], tags=w['tags'], blk=blk))
    return out


FOLDS = collections.Counter()


def fold_middles(res, owner, newnode):
    """Pieces [(block, [(node, point)])] of one road, cut where the owning block changes. A middle piece, cut at
    both ends (X | O | Y), would have externals in two other blocks holding opposite ends. When O is not loaded
    the radio gives the link's slot to one of the externals, and the search, arriving through the other, asks it
    for the wrong end node (null pointer in 0x186cd0, seen in the emulator). So: X | O | X becomes one X piece;
    X | O | Y gives the first half of O's piece to X and the second half to Y, at a new node in the middle."""
    i = 1
    while i < len(res) - 1:
        (bx, px), (bo, po), (by, py) = res[i - 1], res[i], res[i + 1]
        if None in (bx, bo, by) or bo in (bx, by):
            i += 1; continue
        if bx == by:
            merged = px + po[1:] + py[1:]
            if owner.addresses(bx, [q[1] for q in merged]):
                res[i - 1:i + 2] = [(bx, merged)]; FOLDS['middle piece merged (X|O|X)'] += 1
                i = max(1, i - 1); continue
            i += 1; continue
        cum = [0.0]
        for (_, a), (_, b) in zip(po, po[1:]): cum.append(cum[-1] + metres(a, b))
        half = cum[-1] / 2; k = next(j for j in range(1, len(po)) if cum[j] >= half)
        t = (half - cum[k - 1]) / ((cum[k] - cum[k - 1]) or 1)
        (_, a), (_, b) = po[k - 1], po[k]
        mp = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        first, second = po[:k] + [(None, mp)], [(None, mp)] + po[k:]
        if not (owner.addresses(bx, [q[1] for q in first]) and owner.addresses(by, [q[1] for q in second])):
            FOLDS['middle piece kept (out of range)'] += 1; i += 1; continue
        m = newnode(mp); first[-1] = second[0] = (m, mp)
        res[i - 1:i + 2] = [(bx, px + first[1:]), (by, second + py[1:])]; FOLDS['middle piece split (X|O|Y)'] += 1
    return res


def fold_links(links, pos, owner):
    """The same rule as fold_middles on the merged graph: merge_links can join two end pieces of different ways
    into one link of block O that runs from a 2-arm node joined to block X to a 2-arm node joined to block Y.
    X == Y: the link goes to X. X != Y: it is split in the middle, first half to X, second half to Y.
    Links with other blocks at both ends where an end is a junction are left (the original card has those too)."""
    at = collections.defaultdict(list)
    for l in links: at[l['a']].append(l); at[l['b']].append(l)
    plan = {}; touched = set()
    for l in links:
        O = l['blk']
        if l['a'] == l['b']: continue
        oa = [x for x in at[l['a']] if x is not l]; ob = [x for x in at[l['b']] if x is not l]
        Ba, Bb = {x['blk'] for x in oa} - {O}, {x['blk'] for x in ob} - {O}
        if not Ba or not Bb: continue
        if len(oa) != 1 or len(ob) != 1:
            FOLDS['link with other blocks at both ends kept (junction)'] += 1; continue
        if id(l) in touched or id(oa[0]) in plan or id(ob[0]) in plan:
            FOLDS['link with other blocks at both ends kept (neighbour changed)'] += 1; continue
        (X,), (Y,) = Ba, Bb
        if X == Y:
            if owner.addresses(X, l['pts']): plan[id(l)] = ('move', X)
            else: FOLDS['link with other blocks at both ends kept (out of range)'] += 1; continue
        else:
            cum = [0.0]
            for a, b in zip(l['pts'], l['pts'][1:]): cum.append(cum[-1] + metres(a, b))
            half = cum[-1] / 2; k = next(j for j in range(1, len(cum)) if cum[j] >= half)
            t = (half - cum[k - 1]) / ((cum[k] - cum[k - 1]) or 1)
            a, b = l['pts'][k - 1], l['pts'][k]; mp = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            p1, p2 = l['pts'][:k] + [mp], [mp] + l['pts'][k:]
            if not (owner.addresses(X, p1) and owner.addresses(Y, p2)):
                FOLDS['link with other blocks at both ends kept (out of range)'] += 1; continue
            plan[id(l)] = ('split', X, Y, mp, p1, p2)
        touched.update((id(oa[0]), id(ob[0])))
    out = []; new_id = [min(k for k in pos if isinstance(k, int))]
    for l in links:
        d = plan.get(id(l))
        if d is None: out.append(l); continue
        if d[0] == 'move':
            out.append(dict(l, blk=d[1])); FOLDS['link moved to its neighbours\' block'] += 1; continue
        _, X, Y, mp, p1, p2 = d
        m = new_id[0] = new_id[0] - 1; pos[m] = mp      # new negative node id, like the cut nodes
        for blk, pts, a, b in ((X, p1, l['a'], m), (Y, p2, m, l['b'])):
            ln = sum(metres(u, v) for u, v in zip(pts, pts[1:]))
            out.append(dict(l, blk=blk, pts=pts, a=a, b=b, len=ln, f2=max(1, min(0xffff, int(round(ln / LEN_UNIT))))))
        FOLDS['link split between its neighbours\' blocks'] += 1
    return out


# ---------------------------------------------------------------- attributes
CAT_WORDS = ('CARRER', 'CAMÍ', 'PLAÇA', 'AVINGUDA', 'PASSEIG', 'CARRETERA', 'RAMBLA', 'TRAVESSERA', 'RONDA', 'PASSATGE', 'VIA ')


def link_attrs(l, urban_fn):
    t = l['tags']; hw = t.get('highway'); cls = CLASS.get(hw, 0x75)
    f0 = cls | (0x200 if t.get('junction') in ('roundabout', 'circular') else 0) | (0x100 if hw.endswith('_link') else 0)
    ow = t.get('oneway'); f1 = 0
    if ow in ('yes', '1', 'true') or t.get('junction') in ('roundabout', 'circular') or hw == 'motorway' and ow != 'no': f1 |= 0x10
    elif ow == '-1': f1 |= 0x20
    if hw == 'pedestrian': f1 |= 0x800
    if hw == 'service': f1 |= 0x400
    if urban_fn(l): f1 |= 0x40
    if hw == 'motorway': f1 |= 0x4100
    length = sum(metres(a, b) for a, b in zip(l['pts'], l['pts'][1:]))
    return f0, f1, max(1, min(0xffff, int(round(length / LEN_UNIT)))), length


def name_objs(t):
    """[(lang, text)] for the street name; 0x07 Catalan, 0xb3 Spanish (as on the card)"""
    out = []
    ca, es, nm = t.get('name:ca'), t.get('name:es'), t.get('name')
    if nm:
        up = nm.upper()
        lang = 0x07 if (ca and ca == nm) or up.startswith(CAT_WORDS) else 0xb3
        out.append((lang, up))
        if es and es != nm and lang == 0x07: out.append((0xb3, es.upper()))
    return out[:2]


def name_entry(names):
    b = bytes([len(names)]); txt = b''
    for lang, s in names:
        e = s.encode('utf-8')[:120]; b += bytes([lang, len(e)]); txt += e
    return b + txt + b'\0'



def merge_links(links, pos, keep_nodes, urban):
    """join two links at a node that has only those two, when they look the same (block, class, flags, name)"""
    sig = lambda l: (l['blk'], l['f0'], l['f1'] & ~0x30, l['tags'].get('name'), l['tags'].get('ref'))
    alive = {id(l): l for l in links}
    by = collections.defaultdict(list)
    for l in links: by[l['a']].append(l); by[l['b']].append(l)
    for n, ls in list(by.items()):
        ls = [l for l in ls if id(l) in alive]
        if len(ls) != 2 or n in keep_nodes or ls[0] is ls[1]: continue
        x, y = ls
        if sig(x) != sig(y) or x['a'] == x['b'] or y['a'] == y['b']: continue
        # orient x to end at n and y to start at n
        def rev(l):
            ow = l['f1'] & 0x30
            return dict(l, pts=l['pts'][::-1], a=l['b'], b=l['a'], f1=(l['f1'] & ~0x30) | ({0x10: 0x20, 0x20: 0x10}.get(ow, 0)))
        if x['b'] != n: x = rev(x)
        if y['a'] != n: y = rev(y)
        if x['f1'] & 0x30 != y['f1'] & 0x30: continue
        if x['a'] == y['b']: continue
        m = dict(x, pts=x['pts'] + y['pts'][1:], b=y['b'], len=x['len'] + y['len'])
        m['f2'] = max(1, min(0xffff, int(round(m['len'] / LEN_UNIT))))
        del alive[id(ls[0])]; del alive[id(ls[1])]; alive[id(m)] = m
        for e in (m['a'], m['b']):
            by[e] = [l for l in by[e] if id(l) in alive and l is not m] + [m]
    return list(alive.values())


def est_bytes(l):
    """rough bytes a link costs in a detail block (record, list heads, node share, shape, name, level-1 ref)"""
    n = 12 + 8 + 22 + 2 * max(0, len(l['pts']) - 2)
    if l['tags'].get('name'): n += 10
    if l['f0'] & 0xff in L1_CLASSES: n += 6
    return n


def trim_blocks(links, cap, budget):
    """keep each block under cap links and its byte budget: drop unnamed tracks first, then tracks, then
    service roads, then residential dead ends (shortest first)"""
    per = collections.defaultdict(list)
    for l in links: per[l['blk']].append(l)
    out = []; dropped = collections.Counter()
    for b, ls in per.items():
        def prio(l):
            hw = l['tags'].get('highway')
            return (0 if hw == 'track' and not l['tags'].get('name') else 1 if hw == 'track' else 2 if hw == 'service' else
                    3 if hw in ('living_street', 'pedestrian') else 9, l['len'])
        ls = sorted(ls, key=prio)
        bud = budget.get(b, 10 ** 9); tot = sum(est_bytes(l) for l in ls); k = 0
        while k < len(ls) and (len(ls) - k > cap or tot > bud):
            tot -= est_bytes(ls[k]); dropped[ls[k]['tags'].get('highway')] += 1; k += 1
        if k: print(f'  block {b}: {len(ls)} links, dropped {k}', flush=True)
        real = [l['tags'].get('highway') for l in ls[:k] if prio(l)[0] == 9]
        if real: print(f'  WARNING block {b}: dropped {len(real)} real roads', dict(collections.Counter(real)), flush=True)
        out += ls[k:]
    print('  dropped by type:', dict(dropped), flush=True)
    return out


def simplify(pts, tol):
    """Douglas-Peucker in metres"""
    if len(pts) < 3: return list(pts)
    k = math.cos(math.radians(pts[0][1])) * 111319.5; K = 111319.5
    def dist(p, a, b):
        ax, ay, bx, by, px, py = a[0] * k, a[1] * K, b[0] * k, b[1] * K, p[0] * k, p[1] * K
        dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy
        t = 0 if L2 == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L2))
        return math.hypot(px - ax - t * dx, py - ay - t * dy)
    keep = {0, len(pts) - 1}; st = [(0, len(pts) - 1)]
    while st:
        i, j = st.pop(); best = (0, None)
        for m in range(i + 1, j):
            d = dist(pts[m], pts[i], pts[j])
            if d > best[0]: best = (d, m)
        if best[0] > tol: keep.add(best[1]); st += [(i, best[1]), (best[1], j)]
    return [pts[i] for i in sorted(keep)]


# ---------------------------------------------------------------- block encoding helpers
def node_xy(M, p):
    h = M['hdr']; u = to_u(*p); sh = h['shift']
    dx = round((u[0] - h['lon']) / (1 << sh)); dy = round((u[1] - h['lat']) / (1 << sh))
    if not (-32768 <= dx <= 32767 and -32768 <= dy <= 32767): raise ValueError(f'node out of block range ({dx}, {dy})')
    return dx, dy


def stored_u(M, xy):
    h = M['hdr']; return h['lon'] + (xy[0] << h['shift']), h['lat'] + (xy[1] << h['shift'])


def shape_steps(start_u, pts, end_u):
    """intermediate shape points as cumulative (i8, i8) steps of 256 units from the stored start node"""
    out = bytearray(); cur = (start_u[0] >> 8, start_u[1] >> 8); cur = list(cur)
    base = [start_u[0] / 256.0, start_u[1] / 256.0]; pos = list(base)
    for p in pts:
        u = to_u(*p); tx, ty = u[0] / 256.0, u[1] / 256.0
        while True:
            dx, dy = round(tx - pos[0]), round(ty - pos[1])
            if dx == 0 and dy == 0: break
            sx, sy = max(-127, min(127, dx)), max(-127, min(127, dy))
            out += struct.pack('<bb', sx, sy); pos[0] += sx; pos[1] += sy
            if sx == dx and sy == dy: break
    return bytes(out)


def turn_matrix(arm_head):
    """arm_head[i] = heading leaving the node along arm i; cost rule of the radio for nodes without a matrix"""
    n = len(arm_head); m = bytearray()
    for i in range(n):
        arrive = (arm_head[i] + 180) % 360
        for j in range(n):
            if i == j: m.append(90); continue
            a = (arm_head[j] - arrive + 540) % 360 - 180
            m.append(3 if abs(a) < 60 else 5 if a > 0 else 10)
    out = bytes([n, 0]) + bytes(m)
    return out + b'\0' * (len(out) & 1)          # records keep an even size, as on the card


def ban_record(n, bans):
    bits = 0
    for i, j in bans: bits |= 1 << (i * n + j)
    out = bytes([n]) + bits.to_bytes((n * n + 7) // 8, 'little')
    return out + b'\0' * (len(out) & 1)


# ---------------------------------------------------------------- main
def main():
    osm = pickle.load(open(sys.argv[1], 'rb')); outdir = sys.argv[2]
    mains = [(a.split(':')[0], int(a.split(':')[1])) for a in sys.argv[3:]]
    card = Card()
    sub = {}          # detail (f,P) -> main (f,P)
    for f, P in mains:
        M = card.model(f, P)
        for hd, tl, pay in M['s2']:
            fl = struct.unpack_from('<I', hd)[0]; sub[(f, fl >> 12 << 12)] = (f, P)
    inset = set(sub)
    # area samples: our detail blocks + every detail block cited as a neighbour (their areas stay theirs)
    samples = {}
    todo = list(inset); seen = set()
    while todo:
        b = todo.pop()
        if b in seen: continue
        seen.add(b)
        try: samples[b] = own_points(card, *b)
        except Exception: samples[b] = []
        if b in inset:
            for hd, tl, pay in card.model(*b).get('s3', []):
                fb = card.key_block(hd[:8])
                if fb[0] and fb not in seen: todo.append(fb)
    ranges = {}
    for b in samples:
        try:
            h = card.model(*b)['hdr']; r = 32000 * (1 << h['shift']) / U
            ranges[b] = (h['lon'] / U - r, h['lat'] / U - r, h['lon'] / U + r, h['lat'] / U + r)
        except Exception: pass
    owner = Owner(samples, ranges); log('areas from', len(samples), 'blocks')
    links, pos = build_graph(osm, owner, inset)
    log('links in region', len(links), 'blocks', len(inset)); log('border pieces', dict(FOLDS))
    # urban: residential streets around
    res_grid = set()
    for l in links:
        if l['tags'].get('highway') in ('residential', 'living_street'):
            for p in l['pts']: res_grid.add((int(p[0] / 0.001), int(p[1] / 0.001)))
    def urban(l):
        hw = l['tags'].get('highway')
        if hw in ('residential', 'living_street', 'pedestrian'): return True
        if hw in ('motorway', 'motorway_link', 'track'): return False
        ms = l['tags'].get('maxspeed', '')
        if ms.isdigit() and int(ms) <= 50: return True
        if ms.isdigit() and int(ms) >= 70: return False
        mid = l['pts'][len(l['pts']) // 2]; c = (int(mid[0] / 0.001), int(mid[1] / 0.001))
        return sum((c[0] + dx, c[1] + dy) in res_grid for dx in (-1, 0, 1) for dy in (-1, 0, 1)) >= 3
    for i, l in enumerate(links):
        l['f0'], l['f1'], l['f2'], l['len'] = link_attrs(l, urban)
    links = merge_links(links, pos, {r['via'] for r in osm['restrictions']}, urban)
    links = fold_links(links, pos, owner); log('border links', dict(FOLDS))
    import json
    FPATH = os.path.join(outdir, 'factors.json'); FACT = json.load(open(FPATH)) if os.path.exists(FPATH) else {}
    budget = {}
    for b in inset:
        M0 = card.model(*b); w0 = M0['hdr']['w0']
        fixed = 0x60 + 8 * M0['counts'].get(1, 0) + 24 * M0['counts'].get(3, 0) + sum(len(p or b'') for _, _, p in M0.get('s3', [])) + 64
        budget[b] = int(FACT.get('%s:%d' % b, 1.0) * (w0 - fixed))
    links = trim_blocks(links, 760, budget)
    # ---------------- frozen fringe (original links shared with the blocks around the regenerated set)
    import fringe
    FR = fringe.collect(card, inset)
    kept = [(rb, k, inf) for rb, ks in FR['keep'].items() for k, inf in ks.items() if inf and inf['kind'] == 0]
    boxes = [(min(p[0] for p in inf['pts']) - 0.0003, min(p[1] for p in inf['pts']) - 0.0003, max(p[0] for p in inf['pts']) + 0.0003,
              max(p[1] for p in inf['pts']) + 0.0003, inf['pts']) for rb, k, inf in kept]
    def along(l):
        xs = [p[0] for p in l['pts']]; ys = [p[1] for p in l['pts']]
        for x0, y0, x1, y1, pts in boxes:
            if min(xs) >= x0 and max(xs) <= x1 and min(ys) >= y0 and max(ys) <= y1 and all(fringe.poly_dist(p, pts) < 12 for p in l['pts']): return True
        return False
    n0 = len(links); links = [l for l in links if not along(l)]; stats_fr = collections.Counter(dropped_along_fringe=n0 - len(links))
    for (rb, i), p_ in FR['nodes'].items(): pos[('F', rb, i)] = p_
    for rb, k, inf in kept:
        f0, f1, f2, f3 = inf['f']
        links.append(dict(pts=inf['pts'], a=('F', rb, inf['a']), b=('F', rb, inf['b']), blk=rb, way=None, tags={'highway': '_fringe'},
                          f0=f0, f1=f1, f2=f2, f3=f3, len=f2 * LEN_UNIT, raw=inf, orig=(rb, k)))
    stats_fr['kept original links'] = len(kept)
    # snap open ends of the OSM network to fringe nodes
    deg = collections.Counter()
    for l in links: deg[l['a']] += 1; deg[l['b']] += 1
    fgrid = collections.defaultdict(list)
    for (rb, i), p_ in FR['nodes'].items(): fgrid[(int(p_[0] / 0.001), int(p_[1] / 0.001))].append((('F', rb, i), p_))
    snapped = {}
    for l in links:
        if l.get('raw'): continue
        for end in ('a', 'b'):
            n = l[end]
            if deg[n] != 1 or isinstance(n, tuple): continue
            if n in snapped: l[end] = snapped[n]; continue
            p_ = pos[n]; c = (int(p_[0] / 0.001), int(p_[1] / 0.001)); best = None
            for gx in (c[0] - 1, c[0], c[0] + 1):
                for gy in (c[1] - 1, c[1], c[1] + 1):
                    for fid, fp in fgrid.get((gx, gy), []):
                        d_ = metres(p_, fp)
                        if d_ < 40 and (best is None or d_ < best[0]): best = (d_, fid, fp)
            if best:
                snapped[n] = best[1]; l[end] = best[1]
                if end == 'a': l['pts'] = [best[2]] + l['pts'][1:]
                else: l['pts'] = l['pts'][:-1] + [best[2]]
    stats_fr['open ends snapped to fringe nodes'] = len(snapped)
    fnodes_used = {l[e] for l in links for e in ('a', 'b') if isinstance(l[e], tuple)}
    stats_fr['fringe nodes'] = len(FR['nodes']); stats_fr['fringe nodes with a link'] = len(fnodes_used)
    log('fringe', dict(stats_fr))
    for i, l in enumerate(links): l['id'] = i
    log('after merging and trimming', len(links), 'links')
    by_node = collections.defaultdict(list)
    for l in links: by_node[l['a']].append((l['id'], 0)); by_node[l['b']].append((l['id'], 1))
    # links per block, numbered 1..n
    per = collections.defaultdict(list)
    for l in links: per[l['blk']].append(l['id'])
    num = {}
    for b, ids in per.items():
        ids.sort(key=lambda i: (links[i]['f0'] & 0xff, i))
        for k, i in enumerate(ids, 1): num[i] = (b, k)
    # ---------------- level 1: chains of L1-class links inside one sub-tile
    l1set = {l['id'] for l in links if l['f0'] & 0xff in L1_CLASSES}
    def prune(l1set):
        # level 1 is a through network: prune dead-end stubs repeatedly, then drop small pieces
        for _ in range(200):
            deg = collections.Counter()
            for i in l1set: deg[links[i]['a']] += 1; deg[links[i]['b']] += 1
            stubs = {i for i in l1set if (deg[links[i]['a']] == 1 or deg[links[i]['b']] == 1) and links[i]['f0'] & 0xff >= 0x22}
            if not stubs: break
            l1set -= stubs
        adj = collections.defaultdict(list)
        for i in l1set: adj[links[i]['a']].append(i); adj[links[i]['b']].append(i)
        seen_c = set(); small = set()
        for i0 in l1set:
            if i0 in seen_c: continue
            comp = []; st = [i0]; seen_c.add(i0)
            while st:
                i = st.pop(); comp.append(i)
                for n in (links[i]['a'], links[i]['b']):
                    for j in adj[n]:
                        if j not in seen_c: seen_c.add(j); st.append(j)
            if sum(links[i]['len'] for i in comp) < 5000: small |= set(comp)
        l1set -= small
        return l1set
    l1set = prune(set(l1set))
    log('level-1 candidate links after pruning', len(l1set))
    stats = collections.Counter(); newblocks = {}
    def neighbour_index(M, target):
        for idx, (hd, tl, pay) in enumerate(M.get('s3', []), 1):
            if card.key_block(hd[:8]) == target: return idx
        return None
    def l1rank(i):
        l = links[i]; hw = l['tags'].get('highway', ''); u = bool(l['f1'] & 0x40)
        base = {'tertiary': 0, 'tertiary_link': 0, 'secondary_link': 2, 'secondary': 2, 'primary_link': 4, 'primary': 4}.get(hw)
        return None if base is None else (base + (0 if u else 1), l['len'])
    FR1 = fringe.collect(card, set(mains))
    for it in range(40):
        def l1_arms(n): return [(i, e) for i, e in by_node[n] if i in l1set]
        why = collections.Counter()
        def is_l1_node(n, count=False):
            a = l1_arms(n)
            if len(a) != 2:
                if count: why['arms %d' % min(len(a), 4)] += 1
                return True
            (i, ei), (j, ej) = a
            li, lj = links[i], links[j]
            if sub[li['blk']] != sub[lj['blk']]:
                if count: why['main border'] += 1
                return True
            if li['f0'] & 0xff != lj['f0'] & 0xff:
                if count: why['class change'] += 1
                return True
            oi, oj = li['f1'] & 0x30, lj['f1'] & 0x30
            if (oi == 0) != (oj == 0):
                if count: why['oneway change'] += 1
                return True
            if oi and oj:   # one-way chain must keep its direction: i arrives, j leaves (or reverse)
                fwd_i = (oi == 0x10) == (ei == 1); fwd_j = (oj == 0x10) == (ej == 0)
                if fwd_i != fwd_j:
                    if count: why['oneway flip'] += 1
                    return True
            return False
        for n in list(by_node):
            if l1_arms(n): is_l1_node(n, True)
        log('L1 node reasons', dict(why))
        l1links = []; done = set()
        for n in list(by_node):
            if not is_l1_node(n): continue
            for i, e in l1_arms(n):
                if i in done: continue
                chain = []; cur_n = n; ci, ce = i, e
                while True:
                    done.add(ci); chain.append((ci, ce == 1))          # reversed if we enter at its end
                    l = links[ci]; nxt = l['a'] if ce == 1 else l['b']
                    if is_l1_node(nxt): end = nxt; break
                    ci, ce = [x for x in l1_arms(nxt) if x[0] != ci][0]
                    if ci in done: end = nxt; break
                l1links.append(dict(members=chain, a=n, b=end, main=sub[links[chain[0][0]]['blk']]))
        # loops without L1 nodes are left out (rare)
        l1per = collections.defaultdict(list)
        for j, L in enumerate(l1links): l1per[L['main']].append(j)
        l1num = {}
        for m, js in l1per.items():
            for k, j in enumerate(js, 1): l1num[j] = (m, k)
        l1of = {}
        for j, L in enumerate(l1links):
            for i, rev in L['members']: l1of[i] = (j, rev)
        log('level-1 links', len(l1links))
        # ---------------- main blocks
        fails = {}; l1f1 = {}
        for j, L1 in enumerate(l1links):
            ows = {(links[i]['f1'] & 0x30, rev) for i, rev in L1['members']}; f1 = 0
            if all(o for o, r in ows): f1 |= 0x10 if all((o == 0x10) != r for o, r in ows) else 0x20
            l1f1[j] = f1 | links[L1['members'][0][0]]['f1'] & 0x4f40
        l1_by_node = collections.defaultdict(list)
        for j, L in enumerate(l1links): l1_by_node[L['a']].append((j, 0)); l1_by_node[L['b']].append((j, 1))
        # pass 1: external instances of level-1 links in the other main blocks
        plan1 = {}; inst1 = collections.defaultdict(list)
        for m in mains:
            M0 = card.model(*m); js = l1per.get(m, []); ownset = set(js); ext = []; extidx = {}
            for n in dict.fromkeys(n for j in js for n in (l1links[j]['a'], l1links[j]['b'])):
                for j, e in l1_by_node[n]:
                    if j in ownset or j in extidx: continue
                    tm = l1links[j]['main']; ni = neighbour_index(M0, tm)
                    if ni is None or neighbour_index(card.model(*tm), m) is None: stats['L1 join to non-neighbour skipped'] += 1; continue
                    ext.append((j, ni)); extidx[j] = len(js) + len(ext); inst1[j].append((m, extidx[j]))
            plan1[m] = (ext, extidx)
        # level-1 fringe: outer main blocks point at original level-1 links of our main blocks. Point them at our
        # level-1 link that ends nearest to the same place; keep the original level-1 copies/externals that lead out.
        remap1 = {}; extra4 = collections.defaultdict(bytes); nonown1 = {}; attach1 = {}; retj = {}
        for m in mains:
            M0 = card.model(*m); js = l1per.get(m, []); ends = [(pos[l1links[j][e]], j, e) for j in js for e in ('a', 'b')]
            ext, extidx = plan1[m]; ks = FR1['keep'].get(m, {})
            nonown1[m] = [(k, inf) for k, inf in sorted(ks.items()) if inf and inf['kind'] not in (0, 'broken')]
            for q, (k, inf) in enumerate(nonown1[m], 1):
                remap1[(m, k)] = len(js) + len(ext) + q
                for ni_, fl in inf['nodes']:
                    p_ = fringe.node_pos(M0, ni_)
                    cand = [(metres(p_, pos[n]), n) for n in dict.fromkeys(l1links[j][e] for j in js for e in ('a', 'b'))]
                    attach1[(m, k, ni_)] = min(cand)[1] if cand and min(cand)[0] < 300 else ('F1', m, ni_)
                    if isinstance(attach1[(m, k, ni_)], tuple) and attach1[(m, k, ni_)][0] == 'F1': pos[attach1[(m, k, ni_)]] = p_; stats['L1 fringe instance left unattached'] += 1
            for k, inf in sorted(ks.items()):
                if not inf or inf['kind'] != 0 or not ends: continue
                pa, pb = fringe.node_pos(M0, inf['a']), fringe.node_pos(M0, inf['b'])
                d_, j, e = min(min((metres(pa, p_), j, e) for p_, j, e in ends), min((metres(pb, p_), j, e) for p_, j, e in ends))
                stats['L1 fringe retargeted'] += 1
                if d_ > 300: stats['L1 fringe retargeted far (>300 m)'] += 1
                remap1[(m, k)] = js.index(j) + 1; retj[(m, k)] = j
                extra4[j] += b''.join(struct.pack('<HH', t, ni) for t, ni in inf['ents'] if card.key_block(M0['s3'][ni - 1][0][:8]) not in mains)
        # kept copies whose original was a level-1 link we retargeted: our link must name them in its list4
        for m in mains:
            for k, inf in nonown1[m]:
                for t, ni in inf['ents']:
                    tb = card.key_block(card.model(*m)['s3'][ni - 1][0][:8]) if 1 <= ni <= len(card.model(*m)['s3']) else None
                    if tb in mains and not t & 0x400 and (tb, t & 0x3ff) in retj:
                        bi = neighbour_index(card.model(*tb), m)
                        if bi is not None: extra4[retj[(tb, t & 0x3ff)]] += struct.pack('<HH', remap1[(m, k)] | 0x400, bi)
                        else: stats['L1 kept copy without back neighbour'] += 1
        def remap1_ents(M, ents):
            out = b''
            for t, ni in ents:
                tb = card.key_block(M['s3'][ni - 1][0][:8]) if 1 <= ni <= len(M.get('s3', [])) else None
                if tb in mains:
                    nt = remap1.get((tb, t & 0x3ff))
                    if nt is None: stats['L1 fringe entry dropped'] += 1; continue
                    t = (t & 0xfc00) | nt
                out += struct.pack('<HH', t, ni)
            return out
        for m in mains:
            M = copy.deepcopy(card.model(*m)); js = l1per.get(m, [])
            kids = [card.key_block(hd[:8]) for hd, tl, pay in M['s2']]
            own = {j: k for k, j in enumerate(js, 1)}
            ext, extidx = plan1[m]; fr1 = nonown1[m]
            nodes_here = list(dict.fromkeys([n for j in js for n in (l1links[j]['a'], l1links[j]['b'])] + [attach1[(m, k, q)] for k, inf in fr1 for q, fl in inf['nodes']]))
            xy = [node_xy(M, pos[n]) for n in nodes_here]
            recs4 = []
            for n in nodes_here:
                arms = []
                for j, e in l1_by_node[n]:
                    if j in own: arms.append((own[j] | (0x8000 if e else 0), j, e))
                    elif j in extidx: arms.append((extidx[j] | 0xc00 | (0x8000 if e else 0), j, e))
                heads = []
                for r, j, e in arms:
                    i, rev = l1links[j]['members'][0 if e == 0 else -1]; p = links[i]['pts']
                    if e == 0: heads.append(heading(p[0], p[1]) if not rev else heading(p[-1], p[-2]))
                    else: heads.append(heading(p[-1], p[-2]) if not rev else heading(p[0], p[1]))
                for k, inf in fr1:
                    for q, fl in inf['nodes']:
                        if attach1[(m, k, q)] == n:
                            arms.append((remap1[(m, k)] | fl, None, None)); heads.append(0.0)
                extras = [(0x0f, turn_matrix(heads))] if len(arms) >= 1 else []
                recs4.append((0, 0, 3, [extras], [a[0] for a in arms]))
            s5 = []
            for j in js:
                L1 = l1links[j]; mem = b''; f2 = 0; poly = []
                for i, rev in L1['members']:
                    l = links[i]; k = num[i][1]; ci = kids.index(l['blk']) + 1
                    ow = l['f1'] & 0x30; fl = 0
                    if ow: fl = 0x2000 if (ow == 0x10) != rev else 0x4000
                    mem += struct.pack('<HH', k | (0x8000 if rev else 0) | fl, ci); f2 += l['f2']
                    pts = l['pts'][::-1] if rev else l['pts']
                    poly += pts if not poly else pts[1:]
                l0 = links[L1['members'][0][0]]
                sel = simplify(poly, 60.0)[1:-1]
                pl = b''.join(struct.pack('<hh', *node_xy(M, p)) for p in sel)
                L = {3: mem, 5: pl}
                l4 = b''.join(struct.pack('<HH', k | 0x400, neighbour_index(M, om)) for om, k in inst1.get(j, [])) + extra4.get(j, b'')
                if l4: L[4] = l4
                s5.append((l0['f0'] & 0xff | (l0['f0'] & 0x300), l1f1[j], min(0xffff, f2), 0x100, sum(1 << x for x in L), L))
            for j, ni in ext:
                l4 = struct.pack('<HH', l1num[j][1], ni)
                for om, k in inst1[j]:
                    if om != m and neighbour_index(M, om) is not None: l4 += struct.pack('<HH', k | 0x400, neighbour_index(M, om))
                s5.append((0xe000 | (links[l1links[j]['members'][0][0]]['f0'] & 0x1fff), l1f1[j], 0, 0, 0x10, {4: l4}))
            for k, inf in fr1:
                L = dict(inf['L'])
                if inf.get('l2'): L[2] = inf['l2']
                l4 = remap1_ents(M, inf['ents'])
                if l4: L[4] = l4
                s5.append((*inf['f'], sum(1 << x for x in L), L))
            M['s4'] = recs4; M['s8'] = b''.join(struct.pack('<hh', *p) for p in xy); M['s5'] = s5
            M['counts'][4] = M['counts'][8] = len(recs4); M['counts'][5] = len(s5)
            newblocks[m] = M
        for om, M0 in FR1['outer'].items():
            M = copy.deepcopy(M0); changed = False
            for k, l in enumerate(M['s5'], 1):
                if 4 not in l[5]: continue
                new4 = remap1_ents(M, fringe.entries(l[5]))
                if new4 != l[5][4]:
                    L = dict(l[5])
                    if new4: L[4] = new4
                    else: del L[4]
                    M['s5'][k - 1] = (l[0], l[1], l[2], l[3], sum(1 << x for x in L), L); changed = True
            if changed: newblocks[om] = M
        for m in mains:
            f, P = m; d, H, span = card.file(f); w0 = struct.unpack_from('<H', d, P)[0]
            try: used = struct.unpack_from('<H', encode(newblocks[m], min(span[P], 0xffff)), 0)[0]
            except Exception as ex:
                mm = re.search(r'needs (0x[0-9a-f]+)', str(ex)); used = int(mm.group(1), 16) if mm else 0x14000
            if used > w0: fails[m] = used / w0
        log(f'round {it}: L1 links {len(l1links)}; main blocks too big:', {m[1]: round(r, 2) for m, r in fails.items()})
        if not fails: break
        for m, r in fails.items():
            cand = sorted((l1rank(i), i) for i in l1set if sub[links[i]['blk']] == m and l1rank(i) is not None)
            k = max(1, int(len(cand) * min(0.4, (1 - 1 / r) * 0.6 + 0.03)))
            l1set -= {i for _, i in cand[:k]}
        l1set = prune(l1set)
    else:
        raise SystemExit('level-1 network does not fit')
    stats['main blocks'] = len(mains); stats['L1 links'] = len(l1links)
    # ---------------- restrictions -> bans at via nodes
    bans_at = collections.defaultdict(list)
    for r in osm['restrictions']: bans_at[r['via']].append(r)
    graph = dict(links={}, pos={}, alias={})
    # pass 1: the external instances of every link (a border link is stored once, in its owner block; the
    # blocks around it get an external instance). On the card every instance lists all the others in list4,
    # and the radio gives all instances of one link the same identity through these lists.
    plan_ext = {}; inst = collections.defaultdict(list)
    for b in sorted(inset):
        M0 = card.model(*b); ids = per.get(b, []); own = set(ids); ext = []; extidx = {}
        for n in dict.fromkeys(n for i in ids for n in (links[i]['a'], links[i]['b'])):
            for i, e in by_node[n]:
                if i in own or i in extidx or os.environ.get('NOEXT'): continue
                tb = links[i]['blk']; ni = neighbour_index(M0, tb)
                if ni is None or neighbour_index(card.model(*tb), b) is None:
                    stats['join to non-neighbour skipped'] += 1; continue
                ext.append((i, ni)); extidx[i] = len(ids) + len(ext); inst[i].append((b, extidx[i]))
        plan_ext[b] = (ext, extidx)
    # new numbers of the kept original links (own ones are numbered with the block's links, the others follow the externals)
    nonown = {rb: [(k, inf) for k, inf in sorted(ks.items()) if inf and inf['kind'] not in (0, 'broken')] for rb, ks in FR['keep'].items()}
    remap = {}
    for b in inset:
        ids = per.get(b, []); ext, extidx = plan_ext[b]
        for i in ids:
            if links[i].get('orig'): remap[links[i]['orig']] = num[i][1]
        for q, (k, inf) in enumerate(nonown.get(b, []), 1): remap[(b, k)] = len(ids) + len(ext) + q
    def remap_ents(M, ents):
        out = b''
        for t, ni in ents:
            tb = card.key_block(M['s3'][ni - 1][0][:8]) if 1 <= ni <= len(M.get('s3', [])) else None
            if tb in inset:
                nt = remap.get((tb, t & 0x3ff))
                if nt is None: stats['fringe list4 entry dropped'] += 1; continue
                t = (t & 0xfc00) | nt
            out += struct.pack('<HH', t, ni)
        return out
    cent = {}
    def centre(tb):
        if tb not in cent:
            try:
                Mt = card.model(*tb); n = len(Mt['s8']) // 4; ps = [fringe.node_pos(Mt, q) for q in range(0, n, max(1, n // 50))]
                cent[tb] = (sum(x for x, y in ps) / len(ps), sum(y for x, y in ps) / len(ps))
            except Exception: cent[tb] = None
        return cent[tb]
    ban_pairs = collections.defaultdict(set)
    for b in sorted(inset):
        M = copy.deepcopy(card.model(*b)); ids = per.get(b, [])
        own = {i: k for k, i in enumerate(ids, 1)}
        fr_no = nonown.get(b, [])
        nodes_here = list(dict.fromkeys([n for i in ids for n in (links[i]['a'], links[i]['b'])] + [('F', b, q) for k, inf in fr_no for q, fl in inf['nodes']]))
        nidx = {n: k for k, n in enumerate(nodes_here)}
        xy = [node_xy(M, pos[n]) for n in nodes_here]
        ext, extidx = plan_ext[b]
        recs4 = []
        for n in nodes_here:
            arms = []
            for i, e in by_node[n]:
                if i in own: arms.append((own[i] | (0x8000 if e else 0), i, e))
                elif i in extidx: arms.append((extidx[i] | 0xc00 | (0x8000 if e else 0), i, e))
            heads = []
            for r, i, e in arms:
                p = links[i]['pts']; heads.append(heading(p[0], p[1]) if e == 0 else heading(p[-1], p[-2]))
            for k, inf in fr_no:                       # kept original copies/externals at this node
                for q, fl in inf['nodes']:
                    if ('F', b, q) == n:
                        arms.append((remap[(b, k)] | fl, None, None))
                        tb = card.key_block(M['s3'][inf['ents'][0][1] - 1][0][:8]) if inf['ents'] else None
                        c_ = centre(tb) if tb and tb[0] else None
                        heads.append(heading(pos[n], c_) if c_ else 0.0)
            refs = [a[0] for a in arms]
            extras = []
            if len(arms) >= 3:
                extras.append((0x0f, turn_matrix(heads)))
            bans = set()
            for r in bans_at.get(n, []):
                ins = [k for k, (_, i, e) in enumerate(arms) if i is not None and links[i]['way'] == r['frm']]
                outs = [k for k, (_, i, e) in enumerate(arms) if i is not None and links[i]['way'] == r['to']]
                if not ins or not outs: stats['restriction not matched'] += 1; continue
                for a in ins:
                    if r['type'].startswith('no_'): bans |= {(a, o) for o in outs}
                    elif r['type'].startswith('only_'): bans |= {(a, o) for o in range(len(arms)) if o not in outs}
                stats['restrictions applied'] += 1
            if bans and len(arms) >= 2: extras.append((0x77, ban_record(len(arms), bans)))
            for a, o in bans:                          # for the reference router: (link in, its end here, link out, its end)
                if arms[a][1] is not None and arms[o][1] is not None: ban_pairs[n].add((arms[a][1], arms[a][2], arms[o][1], arms[o][2]))
            if extras: recs4.append((0, 0 if len(arms) >= 3 else len(arms), 3, [extras], refs))
            else: recs4.append((0, len(arms), 2, None, refs))
        s5 = []
        for i in ids:
            l = links[i]; L = {}
            if l.get('raw'):                          # kept original link: its own lists, list4 renumbered
                L = dict(l['raw']['L'])
                if i in l1of:
                    j, rev = l1of[i]; L[2] = struct.pack('<H', l1num[j][1] | (0x8000 if rev else 0))
                l4 = remap_ents(M, l['raw']['ents']) + b''.join(struct.pack('<HH', k | 0x400, neighbour_index(M, ob)) for ob, k in inst.get(i, []))
                if l4: L[4] = l4
                s5.append((l['f0'], l['f1'], l['f2'], l['f3'], sum(1 << x for x in L), L))
                graph['links'][(b[0], b[1], own[i])] = dict(a=('n', l['a']), b=('n', l['b']), len=l['len'], speed=None,
                                                             fwd=not l['f1'] & 0x20, bwd=not l['f1'] & 0x10, shape=l['pts'], name=None, cls=l['f0'] & 0xff)
                continue
            nm = name_objs(l['tags'])
            if nm: L[0] = [(0x3c, ('NAME', name_entry(nm), b''))]
            a_u = stored_u(M, xy[nidx[l['a']]]); b_u = stored_u(M, xy[nidx[l['b']]])
            sh = shape_steps(a_u, l['pts'][1:-1], b_u)
            if sh: L[1] = sh
            if i in l1of:
                j, rev = l1of[i]; L[2] = struct.pack('<H', l1num[j][1] | (0x8000 if rev else 0))
            if inst.get(i):
                L[4] = b''.join(struct.pack('<HH', k | 0x400, neighbour_index(M, ob)) for ob, k in inst[i])
            m = sum(1 << x for x in L)
            s5.append((l['f0'], l['f1'], l['f2'], 0x100, m, L))
            graph['links'][(b[0], b[1], own[i])] = dict(a=('n', l['a']), b=('n', l['b']), len=l['len'], speed=None,
                                                         fwd=not l['f1'] & 0x20, bwd=not l['f1'] & 0x10, shape=l['pts'], name=nm[0][1] if nm else None, cls=l['f0'] & 0xff)
        for i, ni in ext:
            tb = links[i]['blk']; tk = num[i][1]
            # as on the card: target's class and flags, f3 0, and the target's level-1 reference
            l4 = struct.pack('<HH', tk, ni)
            for ob, k in inst[i]:                       # the other external instances of the same link
                if ob == b: continue
                oi = neighbour_index(M, ob)
                if oi is not None: l4 += struct.pack('<HH', k | 0x400, oi)
            L = {4: l4}
            if i in l1of:
                j, rev = l1of[i]; L[2] = struct.pack('<H', l1num[j][1] | (0x8000 if rev else 0))
            s5.append((0xe000 | (links[i]['f0'] & 0x1fff), links[i]['f1'], 0, 0, sum(1 << x for x in L), L))
        for k, inf in fr_no:
            L = dict(inf['L'])
            if inf.get('l2'): L[2] = inf['l2']
            l4 = remap_ents(M, inf['ents'])
            if l4: L[4] = l4
            s5.append((*inf['f'], sum(1 << x for x in L), L))
        assert len(s5) == len(ids) + len(ext) + len(fr_no)
        if len(s5) > 1023: raise ValueError(f'{b}: {len(s5)} links > 1023')
        M['s4'] = recs4; M['s8'] = b''.join(struct.pack('<hh', *p) for p in xy); M['s5'] = s5
        M['counts'][4] = M['counts'][8] = len(recs4); M['counts'][5] = len(s5)
        for x in (6, 7, 9):
            if x in M['counts']: M['counts'][x] = 0; M[f's{x}'] = b'' if x == 6 else []
        newblocks[b] = M; stats['detail blocks'] += 1; stats['own links'] += len(ids); stats['external links'] += len(ext)
    # outer original blocks: renumber their list4 entries that point into the regenerated blocks
    for ob, M0 in FR['outer'].items():
        M = copy.deepcopy(M0); changed = False
        for k, l in enumerate(M['s5'], 1):
            if 4 not in l[5]: continue
            new4 = remap_ents(M, fringe.entries(l[5]))
            if new4 != l[5][4]:
                L = dict(l[5])
                if new4: L[4] = new4
                else: del L[4]
                M['s5'][k - 1] = (l[0], l[1], l[2], l[3], sum(1 << x for x in L), L); changed = True
        if changed: newblocks[ob] = M; stats['outer blocks renumbered'] += 1
    for n, p in pos.items(): graph['pos'][('n', n)] = p
    log('detail blocks done')
    # ---------------- list4 entry flags, as on the card (per target link, no exceptions in 8666 targets checked):
    # own target 0; copy (kind 4/6) 0x400; external (kind 5/7) 0x400 | (0x800 if it has list2 else 0x1000)
    # | 0x8000 if its local node is its end. The radio (0x30a01c) uses 0x800/0x1000 to decide which instance of a
    # link gives it its slot when the owner is not loaded; with plain 0x400 two externals wait for each other.
    endref = {}
    def target_flags(tb, tk):
        T = newblocks.get(tb) or card.model(*tb)
        if not 1 <= tk <= len(T['s5']): return None
        kind = T['s5'][tk - 1][0] >> 13
        if kind == 0: return 0
        if kind in (4, 6): return 0x400
        if tb not in endref:
            d = {}
            for r in T['s4']:
                for x in r[4] or []:
                    if x & 0xc00 == 0xc00: d.setdefault(x & 0x3ff, x & 0x8000)
            endref[tb] = d
        return 0x400 | (0x800 if 2 in T['s5'][tk - 1][5] else 0x1000) | endref[tb].get(tk, 0)
    # closure: the instances of one physical link (connected through list4) must each list all the others
    writable = set(newblocks) | set(FR['outer']) | set(FR1['outer'])
    def mdl(b): return newblocks.get(b) or card.model(*b)
    def nbr(M, ni): return card.key_block(M['s3'][ni - 1][0][:8]) if 1 <= ni <= len(M.get('s3', [])) else None
    par = {}
    def find(x):
        while par.setdefault(x, x) != x: par[x] = par[par[x]]; x = par[x]
        return x
    for b in writable:
        M = mdl(b)
        for k, l in enumerate(M['s5'], 1):
            for t, ni in fringe.entries(l[5]):
                tb = nbr(M, ni)
                if tb is None: continue
                try: ok = 1 <= (t & 0x3ff) <= len(mdl(tb)['s5'])
                except Exception: ok = False
                if ok: par[find((b, k))] = find((tb, t & 0x3ff))
    groups = collections.defaultdict(list)
    for x in list(par): groups[find(x)].append(x)
    ext_ends = {}
    def ext_end(b, k):
        """0 or 0x8000: which end of the link an external's node is (its node arm's bit 15); None if not an external"""
        M = mdl(b)
        if M['s5'][k - 1][0] >> 13 not in (5, 7): return None
        if b not in ext_ends:
            d = collections.defaultdict(set)
            for r in M['s4']:
                for x in r[4] or []:
                    if x & 0xc00 == 0xc00: d[x & 0x3ff].add(x & 0x8000)
            ext_ends[b] = d
        e = ext_ends[b].get(k, set())
        return next(iter(e)) if len(e) == 1 else None
    def share(x, y):
        """Do two instances list each other? On the card every pair does, except two externals at opposite ends of
        the link (0 exceptions either way in the IBE files). If they did, an external without its owner loaded
        could pass its slot to the other, and the search would ask it for the end it does not hold."""
        ea, eb = ext_end(*x), ext_end(*y)
        return not (ea is not None and eb is not None and ea != eb)
    for g_ in groups.values():
        owners = [x for x in g_ if mdl(x[0])['s5'][x[1] - 1][0] >> 13 == 0]
        if len(owners) != 1: stats['instance groups with %s owners' % ('no' if not owners else 'several')] += 1; continue
        if any(x[0] == y[0] and share(x, y) for i, x in enumerate(g_) for y in g_[i + 1:]):
            # a block cannot list itself, so two instances of one link in one block never share a slot and one of
            # them stays without (radio error 0x22800015). Keep one per block (the owner, else the highest index:
            # the kept original, which outer blocks point at) and detach the others: no list4, so 0x30a01c lets
            # them take a slot of their own.
            stats['instance groups with two instances in one block'] += 1
            keep = {}
            for b, k in g_:
                if (b, k) == owners[0] or b not in keep or (keep[b] != owners[0] and k > keep[b][1]): keep[b] = (b, k)
            for x in g_:
                if keep[x[0]] != x and x[0] in writable:
                    if x[0] not in newblocks: newblocks[x[0]] = copy.deepcopy(mdl(x[0]))
                    M = newblocks[x[0]]; l = M['s5'][x[1] - 1]; L = dict(l[5]); L.pop(4, None)
                    M['s5'][x[1] - 1] = (l[0], l[1], l[2], l[3], sum(1 << y for y in L), L); stats['duplicate instance detached'] += 1
            g_ = list(keep.values())
        g_ = owners + sorted(x for x in g_ if x != owners[0])
        for b, k in g_:
            if b not in writable:
                continue
            M = mdl(b); l = M['s5'][k - 1]; out = b''; old = fringe.entries(l[5])
            for tb, tk in g_:
                if tb == b: continue
                if not share((b, k), (tb, tk)): stats['externals at opposite ends: not listed'] += 1; continue
                ni = neighbour_index(M, tb)
                if ni is None: stats['group member not a neighbour'] += 1; continue
                out += struct.pack('<HH', tk, ni)
            if sorted((t & 0x3ff, ni) for t, ni in old) != sorted(struct.unpack_from('<HH', out, 4 * i) for i in range(len(out) // 4)):
                if b not in newblocks: newblocks[b] = M = copy.deepcopy(M); l = M['s5'][k - 1]
                L = dict(l[5])
                if out: L[4] = out
                else: L.pop(4, None)
                M['s5'][k - 1] = (l[0], l[1], l[2], l[3], sum(1 << x for x in L), L); stats['list4 closed'] += 1
    nfix = 0
    for b in writable:
        M = newblocks.get(b) or copy.deepcopy(card.model(*b)); changed = False
        for k, l in enumerate(M['s5'], 1):
            if 4 not in l[5]: continue
            out = b''
            for t, ni in fringe.entries(l[5]):
                tb = card.key_block(M['s3'][ni - 1][0][:8]) if 1 <= ni <= len(M['s3']) else None
                fl = target_flags(tb, t & 0x3ff) if tb else None
                if fl is not None and t & 0xfc00 != fl: t = (t & 0x3ff) | fl; nfix += 1
                out += struct.pack('<HH', t, ni)
            if out != l[5][4]:
                L = dict(l[5]); L[4] = out; M['s5'][k - 1] = (l[0], l[1], l[2], l[3], l[4], L); changed = True
        if changed: newblocks[b] = M
    stats['list4 entry flags fixed'] = nfix
    # ---------------- write files
    os.makedirs(outdir, exist_ok=True); over = {}; bad_out = False
    for (f, P), M in newblocks.items():
        d, H, span = card.file(f)
        w0 = struct.unpack_from('<H', d, P)[0]
        try: e = encode(M, min(span[P], 0xffff))
        except Exception as ex:
            mm = re.search(r'needs (0x[0-9a-f]+)', str(ex))
            if mm and (f, P) not in mains: FACT['%s:%d' % (f, P)] = FACT.get('%s:%d' % (f, P), 1.0) * min(0.97, w0 / int(mm.group(1), 16) * 0.98)
            bad_out = True; stats['blocks that failed to encode'] += 1; print('  encode failed', f, P, 'main' if (f, P) in mains else 'detail', 'links', len(M['s5']), 'nodes', len(M['s4']), 'w0', hex(w0), repr(ex)[:80]); continue
        used = struct.unpack_from('<H', e, 0)[0]
        if used > w0:
            stats['blocks larger than original size'] += 1; print('  too big', f, P, hex(used), '>', hex(w0)); bad_out = True
            if (f, P) not in mains: FACT['%s:%d' % (f, P)] = FACT.get('%s:%d' % (f, P), 1.0) * min(0.97, w0 / used * 0.98)
            continue
        e = struct.pack('<H', w0) + e[2:]
        over.setdefault(f, bytearray(d))[P:P + span[P]] = e
        stats['bytes used'] += used; stats['bytes original'] += w0
    if bad_out:
        json.dump(FACT, open(FPATH, 'w'), indent=0)
        print('some blocks did not fit: nothing written; smaller budgets saved in', FPATH, '- run again'); sys.exit(3)
    for f, b in over.items(): open(os.path.join(outdir, f), 'wb').write(bytes(b))
    pickle.dump(dict(graph=graph, links=links, l1links=l1links, num=num, mains=mains, inset=sorted(inset),
                     bans={n: sorted(v) for n, v in ban_pairs.items()}), open(os.path.join(outdir, 'gen.pkl'), 'wb'))
    for k, v in sorted(stats.items()): print(f'  {k}: {v}')


if __name__ == '__main__':
    main()
