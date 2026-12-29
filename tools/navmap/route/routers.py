import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import os
import pickle, json, math, heapq, collections
C = math.cos(math.radians(40.8)); M = 111320
def dist(a, b): return math.hypot((a[0] - b[0]) * C, a[1] - b[1]) * M
def seg_dist(p, a, b):
    ax, ay, bx, by, px, py = a[0] * C, a[1], b[0] * C, b[1], p[0] * C, p[1]
    dx, dy = bx - ax, by - ay; t = max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / ((dx * dx + dy * dy) or 1e-18)))
    return math.hypot(px - ax - t * dx, py - ay - t * dy) * M
# ---------------- card ----------------
VEHICLE_MASK = (0x0001, 0x4001, 0x0100, 0x4100, 0x0060, 0x4060)   # radio 0x1873cc, by vehicle type
def cond_applies(cond_hex, vehicle=0):
    """0x8077 condition (4 bytes): u16 flags, u16 vehicle set. Flags 0x70 = vehicle condition: the ban
    applies if set & mask != 0 (bit 15 inverts: all vehicles except). Flags 0-2 = time condition (time
    domain string; none in the Iberia data, treated as always on). Radio functions 0x187664 / 0x18745c."""
    b = bytes.fromhex(cond_hex); flags = b[0] | b[1] << 8
    if not flags & 0x70: return True
    v = b[2] | b[3] << 8; hit = bool(v & VEHICLE_MASK[vehicle])
    return (not hit) if v & 0x8000 else hit
class Card:
    def __init__(s, path=os.path.join(navpaths.ROUTE_OUT, 'card_graph.pkl')):
        g = pickle.load(open(path, 'rb')); s.L = g['links']; s.pos = g['pos']; s.bans = g['bans']; par = g['parent']
        # conditional turn bans (0x8077): the radio applies them in the emulator; COND_BANS=0 to ignore
        cb = os.path.join(os.path.dirname(path), 'cond_bans.pkl')
        if os.environ.get('COND_BANS', '1') != '0' and os.path.exists(cb):
            s.bans = {k: set(v) for k, v in s.bans.items()}
            for nid, recs in pickle.load(open(cb, 'rb')).items():
                for bans, cond, raw in recs:
                    if cond_applies(cond): s.bans.setdefault(nid, set()).update(bans)
        def find(a):
            while par.get(a, a) != a: a = par[a]
            return a
        s.root = {n: find(n) for n in g['arms']}
        s.copies = collections.defaultdict(list)
        for n, r in s.root.items(): s.copies[r].append(n)
        s.alias = g.get('alias', {})
        canon = lambda x: s.alias.get(x, x)
        s.arms = {}
        for n, al in g['arms'].items():
            s.arms[n] = [canon(ref[1:] if ref and ref[0] == 'ext' else ref) for ref, e in al]
        for a in s.alias: s.L.pop(a, None)
        # turn costs (s): node record 0x0f matrix [in arm][out arm]; see turn_mats.py
        tm = os.path.join(os.path.dirname(path), 'turn_mats.pkl')
        s.tm = pickle.load(open(tm, 'rb')) if os.path.exists(tm) else {}
        s.turn_costs = bool(s.tm)
        ut = os.path.join(os.path.dirname(path), 'uturn.pkl')   # U-turn cost by class/urban (see uturn_tab.py)
        s.uturn = pickle.load(open(ut, 'rb')) if os.path.exists(ut) else {}
        s.at = collections.defaultdict(list)   # root -> [(link, dir leaving)]
        for k, l in s.L.items():
            if l['speed'] is None: continue
            if l['fwd']: s.at[s.root[l['a']]].append((k, 0))
            if l['bwd']: s.at[s.root[l['b']]].append((k, 1))
    def connect(s, seed):
        fw = collections.defaultdict(set); bw = collections.defaultdict(set)
        for k, l in s.L.items():
            if l['speed'] is None: continue
            a, b = s.root[l['a']], s.root[l['b']]
            if l['fwd']: fw[a].add(b); bw[b].add(a)
            if l['bwd']: fw[b].add(a); bw[a].add(b)
        def reach(g, x):
            seen = {x}; st = [x]
            while st:
                for y in g[st.pop()]:
                    if y not in seen: seen.add(y); st.append(y)
            return seen
        r0 = s.root[s.L[s.nearest_link(seed)]['a']]; core = reach(fw, r0) & reach(bw, r0)
        s.ok = {k for k, l in s.L.items() if l['speed'] and s.root[l['a']] in core and s.root[l['b']] in core}
        # keep only links reachable from the seed when turn bans are respected
        k0 = s.nearest_link(seed); seen = set(); st = []
        for dr, ok in ((0, s.L[k0]['fwd']), (1, s.L[k0]['bwd'])):
            if ok: st.append((k0, dr)); seen.add((k0, dr))
        while st:
            k, dr = st.pop(); l = s.L[k]; node = s.root[l['b'] if dr == 0 else l['a']]; outs = s.at[node]
            for k2, dr2 in outs:
                if k2 == k and len(outs) > 1: continue
                if s.banned(node, k, k2): continue
                if (k2, dr2) not in seen: seen.add((k2, dr2)); st.append((k2, dr2))
        s.ok &= {k for k, _ in seen}
    def heading(s, k, dr, at_end):
        l = s.L[k]; sh = l['shape'] or [s.pos[l['a']], s.pos[l['b']]]
        if dr: sh = sh[::-1]
        p, q = (sh[-2], sh[-1]) if at_end else (sh[0], sh[1])
        return math.degrees(math.atan2((q[0] - p[0]) * C, q[1] - p[1])) % 360
    def turn(s, node_root, lin, din, lout, dout):
        """Turn cost in seconds, as the radio adds it to the route time: the node's 0x0f matrix value;
        without a matrix 90 for a U-turn, 0 at a 2-arm node, otherwise 3 (under 60 deg), 5 (right) or 10 (left)."""
        if not s.turn_costs: return 0
        if lin == lout: return s.uturn.get(lin, 90)   # U-turn: radio table by class and urban flag
        n_arms = 0
        for c in s.copies[node_root]:
            arms = s.arms[c]
            if lin in arms and lout in arms:
                m = s.tm.get(c)
                if m and len(m) == len(arms): return m[arms.index(lin)][arms.index(lout)]
                n_arms = max(n_arms, len(arms))
        if n_arms == 0: n_arms = len({k for c in s.copies[node_root] for k in s.arms[c] if k})
        if lin == lout: return 90            # U-turn without a matrix (radio: 89.5 s at a 2-arm node)
        if n_arms <= 2: return 0
        a = (s.heading(lout, dout, False) - s.heading(lin, din, True) + 540) % 360 - 180   # + = right
        return 3 if abs(a) < 60 else 5 if a > 0 else 10   # radio: 3 s up to 57.8 deg, 5/10 from 65.1 deg
    def uturn_ok(s, node_root, k):
        """U-turn back onto the same link at a junction: allowed (at the matrix cost, usually 90 s) when a
        0x0f matrix covers it; at nodes without a matrix it is avoided (radio cost unknown)."""
        return True   # allowed unless banned (0x77/0x8077); cost from the matrix diagonal, else 90 s
    def banned(s, node_root, lin, lout):
        for c in s.copies[node_root]:
            arms = s.arms[c]; bans = s.bans.get(c)
            if not bans: continue
            if lin in arms and lout in arms and (arms.index(lin), arms.index(lout)) in bans: return True
        return False
    def cost(s, k): l = s.L[k]; return l['len'] / (l['speed'] / 3.6)
    def nearest_link(s, p):
        best = (1e9, None)
        for k, l in s.L.items():
            if l['speed'] is None or (hasattr(s, 'ok') and k not in s.ok) or l['cls'] == 0x00: continue
            sh = l['shape'] or [s.pos[l['a']], s.pos[l['b']]]
            if abs(sh[0][1] - p[1]) > .01: continue
            dd = min(seg_dist(p, a, b) for a, b in zip(sh, sh[1:]))
            if dd < best[0]: best = (dd, k)
        return best[1]
    def route(s, o, t, k0=None, kt=None, d0=None):
        k0, kt = k0 or s.nearest_link(o), kt or s.nearest_link(t)
        pq = []; best = {}; prev = {}
        for dr, ok in ((0, s.L[k0]['fwd']), (1, s.L[k0]['bwd'])):
            if d0 is not None and dr != d0: continue   # start direction fixed (car heading)
            if ok: heapq.heappush(pq, (s.cost(k0) / 2, (k0, dr))); best[(k0, dr)] = s.cost(k0) / 2; prev[(k0, dr)] = None
        while pq:
            c, st = heapq.heappop(pq)
            if c > best.get(st, 1e18): continue
            k, dr = st
            if k == kt: break
            l = s.L[k]; node = s.root[l['b'] if dr == 0 else l['a']]
            outs = s.at[node]
            for k2, dr2 in outs:
                if k2 == k and len(outs) > 1 and not s.uturn_ok(node, k): continue
                if s.banned(node, k, k2): continue
                nc = c + s.cost(k2) + s.turn(node, k, dr, k2, dr2); st2 = (k2, dr2)
                if nc < best.get(st2, 1e18): best[st2] = nc; prev[st2] = st; heapq.heappush(pq, (nc, st2))
        else: return None
        path = []; x = st
        while x: path.append(x); x = prev[x]
        path.reverse()
        geo = []; length = 0; names = []
        for k, dr in path:
            l = s.L[k]; sh = l['shape'] or [s.pos[l['a']], s.pos[l['b']]]
            geo += sh if dr == 0 else sh[::-1]; length += l['len']
            if l['name'] and (not names or names[-1] != l['name']): names.append(l['name'])
        return dict(time=c - s.cost(kt) / 2, length=length, geo=geo, names=names, path=path)
# ---------------- OSM ----------------
CLS = {'motorway': 110, 'motorway_link': 60, 'trunk': 90, 'trunk_link': 50, 'primary': 80, 'primary_link': 45, 'secondary': 70, 'secondary_link': 40,
       'tertiary': 55, 'tertiary_link': 35, 'unclassified': 35, 'residential': 25, 'living_street': 10, 'service': 15, 'track': 15, 'road': 25}
class Osm:
    def __init__(s, d=navpaths.ROUTE_OUT + '/'):
        ways = json.load(open(d + 'osm_ways.json')); rs = json.load(open(os.path.join(navpaths.ROUTE_OUT, 'osm_restr.json')))
        s.pos = {}; s.out = collections.defaultdict(list); s.mw = set()
        for w in ways:
            sp = CLS[w['hw']]
            ms = w['maxspeed']
            if ms and ms.isdigit(): sp = min(sp, int(ms) * (0.8 if int(ms) <= 50 else 1))
            ow = w['oneway']; rnd = w['junction'] in ('roundabout', 'circular') or w['hw'] == 'motorway'
            fwd = True; bwd = not (ow in ('yes', '1', 'true') or rnd)
            if ow == '-1': fwd, bwd = False, True
            ns = w['nodes']
            if w['hw'] in ('motorway', 'motorway_link'): s.mw.update(n for n, _, _ in ns)
            for (n1, x1, y1), (n2, x2, y2) in zip(ns, ns[1:]):
                s.pos[n1] = (x1, y1); s.pos[n2] = (x2, y2); L = dist((x1, y1), (x2, y2)); t = L / (sp / 3.6)
                if fwd: s.out[n1].append((n2, w['id'], L, t))
                if bwd: s.out[n2].append((n1, w['id'], L, t))
        s.no = set(); s.only = collections.defaultdict(set)
        for r in rs:
            via = [ref for t, ref, role in r['mem'] if t == 'n' and role == 'via']
            if not via or not r['from'] or not r['to'] or not r['restriction']: continue
            if r['restriction'].startswith('no_'): s.no.add((r['from'][0], via[0], r['to'][0]))
            else: s.only[(r['from'][0], via[0])].add(r['to'][0])
    def connect(s, seed):
        bw = collections.defaultdict(set)
        for n, outs in s.out.items():
            for n2, *_ in outs: bw[n2].add(n)
        def reach(nb, x):
            seen = {x}; st = [x]
            while st:
                for y in nb(st.pop()):
                    if y not in seen: seen.add(y); st.append(y)
            return seen
        a = min((n for n in s.out if abs(s.pos[n][1] - seed[1]) < .01), key=lambda n: dist(s.pos[n], seed))
        s.core = reach(lambda x: [o[0] for o in s.out[x]], a) & reach(lambda x: bw[x], a)
    def nearest_node(s, p):
        return min((n for n in s.out if abs(s.pos[n][1] - p[1]) < .01 and (not hasattr(s, 'core') or n in s.core) and n not in s.mw), key=lambda n: dist(s.pos[n], p))
    def route(s, o, t):
        a, b = s.nearest_node(o), s.nearest_node(t)
        pq = [(0, (None, a, None))]; best = {(None, a, None): 0}; prev = {(None, a, None): None}
        while pq:
            c, st = heapq.heappop(pq)
            if c > best.get(st, 1e18): continue
            pn, n, wid = st
            if n == b: break
            outs = s.out[n]
            for n2, w2, L, tt in outs:
                if n2 == pn and len(outs) > 1: continue
                if wid is not None and ((wid, n, w2) in s.no or ((wid, n) in s.only and w2 not in s.only[(wid, n)])): continue
                st2 = (n, n2, w2); nc = c + tt
                if nc < best.get(st2, 1e18): best[st2] = nc; prev[st2] = st; heapq.heappush(pq, (nc, st2))
        else: return None
        path = []; x = st
        while x: path.append(x); x = prev[x]
        path.reverse(); geo = [s.pos[x[1]] for x in path]
        return dict(time=c, length=sum(dist(p, q) for p, q in zip(geo, geo[1:])), geo=geo)
def overlap(g1, g2, tol=20):
    """Share of g1's length lying within tol metres of polyline g2."""
    segs = list(zip(g2, g2[1:])); tot = ok = 0
    for p, q in zip(g1, g1[1:]):
        L = dist(p, q); m = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2); tot += L
        if any(seg_dist(m, a, b) < tol for a, b in segs if abs(a[1] - m[1]) < .003 or abs(b[1] - m[1]) < .003): ok += L
    return ok / tot if tot else 0
