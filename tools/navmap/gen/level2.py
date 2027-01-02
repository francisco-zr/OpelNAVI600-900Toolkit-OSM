"""Level 2 over regenerated main blocks.

The level-2 blocks of nav00001.dat list, for each level-2 link, the level-1 links it stands for (list 3: u16 link
number | 0x8000 reversed | 0x2000/0x4000 carriageway, u16 index into the level-2 block's section 2). When the main
(level-1) blocks are regenerated, those numbers point at other links. Here each level-2 link whose members lie in
the regenerated main blocks gets a new member chain: the path through the new level-1 network that follows the old
members' course between the same end points. Level-2 links, their numbers, nodes and instance lists stay as they
are, so nothing outside the two level-2 blocks changes.

Every instance of a level-1 link carries list 2 = its owner's parent level-2 link (u16 number | 0x8000 when the
level-1 link runs against it); level-1 links that belong to no level-2 link have no list 2.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct, heapq, collections, math, os

import fringe

L2FILE = 'nav00001.dat'


def members(l):
    m = l[5].get(3, b'')
    return [struct.unpack_from('<HH', m, 4 * q) for q in range(len(m) // 4)]


def parents(card, mains):
    """level-2 blocks with a regenerated main block among their children: {L2 block: model}"""
    from rnwdec2 import all_blocks
    out = {}
    for h in all_blocks(L2FILE)[1]:
        if 5 not in h['secs']: continue
        try: M = card.model(L2FILE, h['P'])
        except Exception: continue
        if any(card.key_block(hd[:8]) in mains for hd, tl, pay in M['s2']): out[(L2FILE, h['P'])] = M
    return out


def metres(a, b):
    k = math.cos(math.radians((a[1] + b[1]) / 2)) * 111319.5
    return math.hypot((a[0] - b[0]) * k, (a[1] - b[1]) * 111319.5)


def sample(pts, step=40.0):
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        d = metres(a, b); n = int(d // step)
        out += [(a[0] + (b[0] - a[0]) * q / (n + 1), a[1] + (b[1] - a[1]) * q / (n + 1)) for q in range(1, n + 1)] + [b]
    return out


class Detail:
    """the new detail network, to find the course of each level-2 link before level 1 is built"""

    def __init__(s, links, by_node, pos):
        s.links = links; s.by_node = by_node; s.pos = pos; s._jumps = {}
        s.grid = collections.defaultdict(list)
        for n in by_node: s.grid[(int(pos[n][0] / 0.001), int(pos[n][1] / 0.001))].append(n)

    def near(s, p, r):
        c = (int(p[0] / 0.001), int(p[1] / 0.001)); out = []
        for gx in range(c[0] - 2, c[0] + 3):
            for gy in range(c[1] - 2, c[1] + 3):
                out += [(metres(s.pos[n], p), n) for n in s.grid.get((gx, gy), [])]
        return sorted(x for x in out if x[0] <= r)

    def path(s, starts, ends, guide, maxdev=600.0, banned=frozenset()):
        """cheapest walk over detail links from starts {node: cost} to ends {node: cost}; a link costs its length,
        weighted by how far it lies from the guide polyline; banned links are not used. Returns [(link id, reversed)]
        or None"""
        dev = {}; L = s.links
        def cost(i):
            if i not in dev:
                pts = sample(L[i]['pts'], 25.0); d = sum(fringe.poly_dist_many(pts, guide)) / len(pts)
                dev[i] = None if d > maxdev else L[i]['len'] * (1 + (d / 10.0) ** 2) + 0.5
            return dev[i]
        best = dict(starts); prev = {}; q = [(c, n) for n, c in starts.items()]; heapq.heapify(q); done = None
        while q:
            c, n = heapq.heappop(q)
            if c > best.get(n, 1e18): continue
            if n in ends and (done is None or c + ends[n] < done[0]): done = (c + ends[n], n)
            if done and c > done[0]: break
            for i, e in s.by_node[n]:
                if L[i]['f1'] & (0x10 if e else 0x20): continue            # one-way: 0x10 forward only, 0x20 backward only
                if i in banned: continue
                # no service roads (f1 bit 10): 3 of 243,460 level-1 members on the card. A level-2 node on one carriageway
                # of the A-23 near Nueno, where the card's dual road ended and OSM's motorway goes on: the northbound
                # course left it over a 432 m service road to the other carriageway, which went onto level 1 and made
                # the A-23 northbound cost 35 times the card's (the wider ends reach the other carriageway instead)
                if L[i]['f1'] & 0x400: continue
                if L[i]['f0'] & 7 >= 6: continue            # tracks (class 6/7) are never level-2 courses
                w = cost(i)
                if w is None: continue
                m = L[i]['a'] if e else L[i]['b']
                if c + w < best.get(m, 1e18): best[m] = c + w; prev[m] = (n, i, bool(e)); heapq.heappush(q, (c + w, m))
            # kept original links end at nodes the new network may not share (the card leaves short pieces at
            # level-1 nodes out of member lists too): allow a jump from or to such a node
            for d, m in s.jumps(n):
                w = 3 * d + 30
                if c + w < best.get(m, 1e18): best[m] = c + w; prev[m] = (n, None, False); heapq.heappush(q, (c + w, m))
        if not done: return None
        out = []; n = done[1]
        while n in prev:
            p, i, rev = prev[n]; out.append((i, rev)); n = p
        return out[::-1]

    def diag(s, guide, r=150.0, maxdev=2000.0):
        """why a course failed (L2_DIAG): how far along the guide the walk gets from the start nodes"""
        st = [n for d, n in s.near(guide[0], r)]; en = {n for d, n in s.near(guide[-1], r)}
        if not st: return 'no node within %d m of the start %s' % (r, guide[0])
        if not en: return 'no node within %d m of the end %s' % (r, guide[-1])
        seen = set(st); q = list(st); L = s.links; blocked = collections.Counter()
        while q:
            n = q.pop()
            for i, e in s.by_node[n]:
                if L[i]['f1'] & (0x10 if e else 0x20): blocked['one-way'] += 1; continue
                if L[i]['f1'] & 0x400: blocked['service road'] += 1; continue
                pts = sample(L[i]['pts'], 25.0)
                if sum(fringe.poly_dist_many(pts, guide)) / len(pts) > maxdev: blocked['off the guide'] += 1; continue
                m = L[i]['a'] if e else L[i]['b']
                if m not in seen: seen.add(m); q.append(m)
            for d, m in s.jumps(n):
                if m not in seen: seen.add(m); q.append(m)
        if seen & en: return 'reachable within %d m of the guide (failed only with the narrower tries)' % maxdev
        best = min(seen, key=lambda n: metres(s.pos[n], guide[-1]))
        # how far along the guide the walk got
        gl = [0.0]
        for a, b in zip(guide, guide[1:]): gl.append(gl[-1] + metres(a, b))
        far = max(seen, key=lambda n: gl[min(range(len(guide)), key=lambda q: metres(guide[q], s.pos[n]))])
        qf = min(range(len(guide)), key=lambda q: metres(guide[q], s.pos[far]))
        return 'stuck: %d nodes reached, nearest to the end %.0f m away at %s; furthest along the guide %.0f of %.0f m at %s; %s' % (
            len(seen), metres(s.pos[best], guide[-1]), tuple(round(x, 5) for x in s.pos[best]), gl[qf], gl[-1],
            tuple(round(x, 5) for x in s.pos[far]), dict(blocked))

    def jumps(s, n, r=80.0):
        if n not in s._jumps:
            s._jumps[n] = [(d, m) for d, m in s.near(s.pos[n], r) if m != n and (isinstance(n, tuple) or isinstance(m, tuple))]
        return s._jumps[n]


def old_detail_poly(card, blk, k):
    """points of the original detail link k of block blk, from its start node"""
    D = card.model(*blk); ln = fringe.link_nodes(D, k)
    a = [i for i, fl in ln if not fl & 0x8000]; b = [i for i, fl in ln if fl & 0x8000]
    if not a or not b: return None
    pa = fringe.node_pos(D, a[0])
    return [pa] + fringe.shape_pts(D, k, pa) + [fringe.node_pos(D, b[0])]


def guide_of(card, kids, l, only=None):
    """the old course of a level-2 link, in its direction: the detail links its level-1 members stand for (on a
    divided road, the carriageway used in that direction). Level-1 nodes lie near, not on, the detail nodes.
    only: [(u16, main block)] to follow only those members."""
    g = []
    for t, ci in members(l):
        if not 1 <= ci <= len(kids): continue
        m = kids[ci - 1]
        if only is not None and (t, m) not in only: continue
        M1 = card.model(*m)
        if not 1 <= (t & 0x3ff) <= len(M1['s5']): continue     # a stale member (only a guide: skip it)
        l1 = M1['s5'][(t & 0x3ff) - 1]
        k1 = [card.key_block(hd[:8]) for hd, tl, pay in M1['s2']]
        ms = members(l1)
        ms = [(u, c) for u, c in ms if not u & (0x2000 if t & 0x8000 else 0x4000)]
        if t & 0x8000: ms = [(u ^ 0x8000, c) for u, c in ms[::-1]]
        for u, c in ms:
            if not 1 <= c <= len(k1): continue
            p = old_detail_poly(card, k1[c - 1], u & 0x3ff)
            if p is None: continue
            if u & 0x8000: p = p[::-1]
            g += p
    return g or None


def targets(card, mains):
    """the level-2 links (owners) whose members lie in the regenerated main blocks, with their old course.
    Returns (L2 blocks {block: model}, [dict(key=(L2 block, k), guide=points, dirs=('fw', 'bw'))])"""
    P2 = parents(card, set(mains)); out = []
    for b, M in sorted(P2.items()):
        kids = [card.key_block(hd[:8]) for hd, tl, pay in M['s2']]
        for k, l in enumerate(M['s5'], 1):
            # owners and copies: a copy lists the members in its own level-2 block's area, and only it names them
            # (copies left alone kept the card's numbers in regenerated main blocks: a motorway listed links 60 km
            # away). Externals list one member, set from their group's rebuilt instances (build).
            if l[0] >> 13 in (5, 7) or not any(1 <= ci <= len(kids) and kids[ci - 1] in mains for t, ci in members(l)): continue
            g = guide_of(card, kids, l)
            # one-way: 0x10 = only in the link's direction, 0x20 = only against it
            dirs = ('fw',) if l[1] & 0x10 else ('bw',) if l[1] & 0x20 else ('fw', 'bw')
            ends = {}
            for i, r in enumerate(M.get('s4') or []):
                for fl in r[4] or []:
                    if fl & 0x3ff == k and fl & 0xc00 != 0xc00: ends[bool(fl & 0x8000)] = fringe.node_pos(M, i)
            out.append(dict(key=(b, k), guide=g, dirs=dirs, runs=member_runs(card, kids, l, mains),
                            cls=l[0] & 7, nodes=(ends.get(False), ends.get(True))))
    return P2, out


def l1_end(card, m, t, last):
    """position of level-1 member t (u16 as in list 3) of main block m at the level-2 link's start (last False)
    or end (last True)"""
    try: M1 = card.model(*m)
    except Exception: return None
    k = t & 0x3ff; at_end = last != bool(t & 0x8000)
    for i, r in enumerate(M1.get('s4') or []):
        for fl in r[4] or []:
            if fl & 0x3ff == k and not fl & 0x400 and bool(fl & 0x8000) == at_end: return fringe.node_pos(M1, i)
    return None


def member_runs(card, kids, l, mains):
    """A level-2 link's members split into runs: ('keep', [(main, u16)]) in main blocks not regenerated now
    (the card's, or regenerated by an earlier run: their numbers hold), and ('new', guide, start, end) in the
    regenerated ones, with the points where the course must start and end: the node of the kept member next to
    it, or None at the level-2 link's own ends. None when every member lies in the regenerated blocks.
    Rebuilding the whole course over a network that holds only the regenerated area failed for every level-2 link
    that runs on into another area, and left its old numbers in the regenerated blocks (they named unrelated
    links, up to 58 km away: 330 of 572 level-2 nodes in Catalonia had member chains that did not meet)."""
    ms = [(t, kids[ci - 1]) for t, ci in members(l) if 1 <= ci <= len(kids)]
    if all(m in mains for t, m in ms): return None
    runs = []
    for t, m in ms:
        kind = 'new' if m in mains else 'keep'
        if runs and runs[-1][0] == kind: runs[-1][1].append((m, t))
        else: runs.append((kind, [(m, t)]))
    out = []
    for q, (kind, mem) in enumerate(runs):
        if kind == 'keep': out.append(('keep', mem)); continue
        g = guide_of(card, kids, l, only=[(t, m) for m, t in mem])
        st = en = None
        if q > 0:
            pm, pt = ([x for x in runs[q - 1][1] if not x[1] & 0x4000] or runs[q - 1][1])[-1]
            st = l1_end(card, pm, pt, True)
        if q + 1 < len(runs):
            nm, nt = ([x for x in runs[q + 1][1] if not x[1] & 0x4000] or runs[q + 1][1])[0]
            en = l1_end(card, nm, nt, False)
        out.append(('new', g, st, en))
    return out


def heading(a, b):
    k = math.cos(math.radians(a[1])); return math.atan2(b[1] - a[1], (b[0] - a[0]) * k)


def course_ends(targets):
    """(point, heading) at both ends of every level-2 link's old course"""
    pts = []
    for t in targets:
        gs = [t['guide']] if not t.get('runs') else [r[1] for r in t['runs'] if r[0] == 'new']
        for g in gs:
            if g and len(g) >= 2: pts += [(g[0], heading(g[0], g[1])), (g[-1], heading(g[-2], g[-1]))]
    return pts


def split(links, pts, node_at, near_r=40.0, node_r=20.0):
    """put a node on the new road at each point (point, heading) where no node lies near: split the regenerated
    links that pass within near_r metres in that direction. node_at(point) makes a node.
    Returns the new link list and the number of splits."""
    grid = collections.defaultdict(list)
    for q, (p, h) in enumerate(pts): grid[(int(p[0] / 0.002), int(p[1] / 0.002))].append(q)
    out = []; n = 0
    for l in links:
        if l.get('raw') or len(l['pts']) < 2:
            out.append(l); continue
        cuts = []
        cells = {(int(p[0] / 0.002) + dx, int(p[1] / 0.002) + dy) for p in l['pts'] for dx in (-1, 0, 1) for dy in (-1, 0, 1)}
        for q in {q for c in cells for q in grid.get(c, [])}:
            p, h = pts[q]
            best = None
            for s_ in range(len(l['pts']) - 1):
                a, b = l['pts'][s_], l['pts'][s_ + 1]
                d = fringe.seg_dist(p, a, b)
                if d > near_r: continue
                dh = abs((heading(a, b) - h + math.pi) % (2 * math.pi) - math.pi)
                if min(dh, math.pi - dh) > math.radians(40): continue
                if best is None or d < best[0]: best = (d, s_)
            if best is None: continue
            s_ = best[1]; a, b = l['pts'][s_], l['pts'][s_ + 1]
            k = math.cos(math.radians(a[1])); dx, dy = (b[0] - a[0]) * k, b[1] - a[1]; L2 = dx * dx + dy * dy
            u = 0 if L2 == 0 else max(0.0, min(1.0, (((p[0] - a[0]) * k) * dx + (p[1] - a[1]) * dy) / L2))
            x = (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)
            if min(metres(x, l['pts'][0]), metres(x, l['pts'][-1])) < node_r: continue
            cuts.append((s_, u, x))
        if not cuts:
            out.append(l); continue
        cuts.sort(); prev = l['a']; cur = [l['pts'][0]]; si = 0; pieces = []
        for s_, u, x in cuts:
            cur += l['pts'][si + 1:s_ + 1]; si = s_
            if metres(cur[-1], x) < 1.0 and len(cur) > 1: cur = cur[:-1]
            if pieces and metres(x, pieces[-1][2][-1]) < node_r: continue
            nd = node_at(x); pieces.append((prev, nd, cur + [x])); prev = nd; cur = [x]
        cur += l['pts'][si + 1:]
        pieces.append((prev, l['b'], cur))
        for a_, b_, ps in pieces:
            if len(ps) < 2: continue
            m = dict(l); m['a'], m['b'], m['pts'] = a_, b_, ps
            frac = sum(metres(u, v) for u, v in zip(ps, ps[1:])) / max(1e-6, sum(metres(u, v) for u, v in zip(l['pts'], l['pts'][1:])))
            m['len'] = l['len'] * frac; m['f2'] = max(1, int(round(m['len'] / fringe.LEN_UNIT)))
            out.append(m)
        n += len(pieces) - 1
    return out, n


def plan(P2, targets, links, by_node, pos, log=print, kept_groups=None):
    """the detail course of every level-2 link in targets, over the new detail network.
    Returns dict(owners={(L2 block, k): dict(fw=[(i, rev)], bw=...)}, force=set of detail links, ends=set of nodes):
    force/ends must become level-1 links/nodes. A link id None in a course is a jump (see Detail.path).
    kept_groups: {detail link: (key, carriageway flag 0/0x2000/0x4000)} for the members of kept original level-1
    links and instances (one key per link), which stay whole."""
    net = Detail(links, by_node, pos)
    owners = {}; stats = collections.Counter(); failed = set()
    # The courses of the level-2 links that meet at a level-2 node must meet at one detail node: the radio steps
    # from one level-2 link's level-1 members to the next one's there (on the card all member chains at a level-2
    # node end at one level-1 node: 596 of 596 in Catalonia). At a grade-separated junction the roads share no OSM
    # node, and each course took the nodes nearest the level-2 node: the chains ended up to 800 m apart and the
    # radio could not leave the motorway there (Girona Sud: it drove on to the next exit). Courses are planned
    # motorways first, and later ones prefer the nodes the earlier ones used at that level-2 node.
    used = collections.defaultdict(set); PEN = 400.0
    nkey = lambda p: (round(p[0] * 1e4), round(p[1] * 1e4)) if p else None
    def ends_at(p, r, hub):
        got = {n: 10 * d for d, n in net.near(p, r)}
        if hub:
            for n in got:
                if n not in hub: got[n] += PEN
            for n in hub:
                if n not in got and n in s_pos: got[n] = 10 * metres(s_pos[n], p)
        return got
    s_pos = pos
    kept_groups = kept_groups or {}
    glen = collections.Counter()
    for i, kf in kept_groups.items(): glen[kf] += links[i]['len']
    def partial_kept(res):
        """kept level-1 links a course runs over only in part: less than three quarters of the length of the members
        on the carriageways it uses and the shared ones (flag 0). A dual carriageway's kept link lists both
        carriageways (member flags 0x2000 and 0x4000) and a course in one direction runs over one; counted over both,
        every dual kept link was partial, the course was planned again without it and went over local roads (level-2
        link 196608:153 at Andoain: 3.4 km beside the A-15, card 1.4 km). By length, not by member: a course can jump
        over a short member at a kept node (Detail.path) and still runs the whole link."""
        out = set()
        for c in res.values():
            got = collections.Counter()
            for i, r in (c or []):
                if i is not None and i in kept_groups: got[kept_groups[i]] += links[i]['len']
            for k in {k for k, f in got}:
                need = {f for kk, f in got if kk == k} | {0}
                if sum(got[(k, f)] for f in need) < 0.75 * sum(glen[(k, f)] for f in need): out.add(k)
        return out
    def course(g, sp, ep, dirs, hs=None, he=None, banned=frozenset()):
        # the end points: nodes within 40 m, else within 150 m (a level-2 node at a grade-separated junction can
        # lie away from every OSM node); the guide: within 600 m, else 2 km (an old course across a new road layout)
        res = {}
        # Last, ends within 400 m: at a grade-separated junction one carriageway can pass the level-2 node 200 m
        # away (the N-I at Andoain, level-2 link 196608:147: its course against the link found no node within
        # 150 m of the end, the link lost every member and Tolosa's N-I links had no level-2 parent; Tolosa ->
        # Donostia went round by Zarautz).
        tries = ([('hub', 600.0)] if hs or he else []) + [(40, 600.0), (150, 600.0), (150, 2000.0), (400, 2000.0)]
        for r, dev in tries:
            if r == 'hub':        # prefer the nodes earlier courses used there, without excluding nodes near the end
                # (hard restriction to hubs forced courses onto fringe nodes 350 m away off the motorway: Sant Cugat 125).
                # Hubs only within 250 m count; among them and nearby nodes the walk chooses by distance + PEN.
                pa0, pb0 = sp or g[0], ep or g[-1]
                hsn = {n for n in (hs or ()) if n in s_pos and metres(s_pos[n], pa0) <= 250.0}
                hen = {n for n in (he or ()) if n in s_pos and metres(s_pos[n], pb0) <= 250.0}
                st = ends_at(pa0, 150, hsn or None); en = ends_at(pb0, 150, hen or None)
            else: st = ends_at(sp or g[0], r, hs); en = ends_at(ep or g[-1], r, he)
            # a short level-2 link (56 m west of Zarautz): the nodes around its two ends are the same ones, the walk
            # from them is empty and the retry without them had no end left. Each node belongs to the end it is nearer.
            pa_, pb_ = sp or g[0], ep or g[-1]
            if set(st) & set(en):
                near_a = lambda n: metres(s_pos[n], pa_) <= metres(s_pos[n], pb_)
                st2 = {n: c for n, c in st.items() if near_a(n)}; en2 = {n: c for n, c in en.items() if not near_a(n)}
                if st2 and en2: st, en = st2, en2
            for dr in dirs:
                if res.get(dr) is not None: continue
                s0, e0, gg = (st, en, g) if dr == 'fw' else (en, st, g[::-1])
                p = net.path(s0, e0, gg, maxdev=dev, banned=banned)
                if p == []: p = net.path(s0, {n: c for n, c in e0.items() if n not in s0}, gg, maxdev=dev, banned=banned)
                res[dr] = p
            if all(res.get(dr) is not None for dr in dirs):
                if r == 'hub' and (hsn or hen): stats['level-2 course at the nodes of the other courses there'] += 1
                break
            if r != 'hub': stats['level-2 course retried (wider ends or guide)'] += 1
        return res
    # A kept level-1 link keeps its ends (its outer instances do): a level-2 course over only part of its members
    # cannot list it. It listed the whole link (the card's 84 m trunk link at Elgoibar, level-2 link 196608:80, came
    # out 4.6 km long over the motorway's kept link) and took the kept link's level-2 parent from the level-2 link
    # that really owns it. Such a course is planned again without those kept links, and kept if that fails.
    DBG = [False]
    def show(c):
        return [(i, links[i]['tags'].get('highway'), links[i]['tags'].get('ref'), round(links[i]['len']), kept_groups.get(i),
                 tuple(round(v, 4) for v in links[i]['pts'][0]), tuple(round(v, 4) for v in links[i]['pts'][-1])) if i is not None else 'jump' for i, r in (c or [])]
    def split_guide_gaps(g, gap_m=100.0):
        """split a guide polyline where consecutive points jump by more than gap_m"""
        if not g or len(g) < 2: return [g] if g else []
        cuts = [q for q in range(1, len(g)) if metres(g[q - 1], g[q]) > gap_m]
        if not cuts: return [g]
        out = []; a = 0
        for b in cuts + [len(g)]:
            seg = g[a:b]
            if len(seg) >= 2: out.append(seg)
            a = b
        return out

    def course_whole(g, sp, ep, dirs, hs=None, he=None):
        gs = split_guide_gaps(g)
        if len(gs) > 1:
            sub = []
            ok = True
            for q, gr in enumerate(gs):
                r = course(gr, sp if q == 0 else None, ep if q == len(gs) - 1 else None, dirs,
                           hs if q == 0 else None, he if q == len(gs) - 1 else None)
                if any(r.get(dr) is None for dr in dirs): ok = False; break
                sub.append(r)
            if ok:
                cat = lambda x: [y for q, r in enumerate(sub) for y in ([(None, False)] if q and r[x] and sub[q - 1][x] else []) + (r[x] or [])]
                res = {dr: cat(dr) for dr in dirs}
                stats['level-2 courses split at member-chain gaps'] += 1
            else:
                res = course(g, sp, ep, dirs, hs, he)
        else:
            res = course(g, sp, ep, dirs, hs, he)
        if DBG[0]:
            for dr in dirs: log('L2_DEBUG course', dr, 'ends', sp, ep, 'hubs', hs, he, show(res.get(dr)))
            log('L2_DEBUG partial kept', partial_kept(res) if all(res.get(dr) is not None for dr in dirs) else None)
            for dr in dirs:
                got = collections.Counter(kept_groups[i] for i, r in (res.get(dr) or []) if i is not None and i in kept_groups)
                log('L2_DEBUG groups', dr, [(kf, n, round(glen[kf])) for kf, n in sorted(got.items(), key=str)])
        if any(res.get(dr) is None for dr in dirs): return res
        part = partial_kept(res)
        if not part: return res
        ban = frozenset(i for i, (k, f) in kept_groups.items() if k in part)
        res2 = course(g, sp, ep, dirs, hs, he, banned=ban)
        if all(res2.get(dr) is not None for dr in dirs) and not partial_kept(res2):
            stats['level-2 course moved off part of a kept level-1 link'] += 1; return res2
        stats['level-2 course over part of a kept level-1 link (no other course)'] += 1
        return res
    def first_last(c):
        st = steps(c, links); xs = [x for x in st if x[0] is not None]
        return (xs[0][2], xs[-1][3]) if xs else (None, None)
    for t in sorted(targets, key=lambda t: (t.get('cls', 7), t['key'])):
        g = t['guide']; b, k = t['key']
        DBG[0] = os.environ.get('L2_DEBUG') == '%d:%d' % (b[1], k)
        if DBG[0]: log('L2_DEBUG target', b, k, 'guide', [tuple(round(v, 4) for v in p) for p in g], 'runs', [r[0] if r[0] == 'keep' else (r[0], r[2], r[3]) for r in t.get('runs') or []])
        if t.get('runs'):
            runs = []; ok = True
            for r in t['runs']:
                if r[0] == 'keep': runs.append(r); continue
                _, gr, sp, ep = r
                if not gr: ok = False; break
                res = course_whole(gr, sp, ep, t['dirs'])
                if any(res[dr] is None for dr in t['dirs']): ok = False; break
                runs.append(('new', res.get('fw'), res.get('bw')))
            if not ok:
                stats['level-2 link without a course (part in the regenerated blocks)'] += 1; log('  level 2: no partial course for', b[1], k)
                failed.add((b, k)); continue
            # fw/bw: the new runs, joined by jumps, for the users of whole courses (level-1 forcing, dual links)
            nr = [r for r in runs if r[0] == 'new']
            cat = lambda rs, x: [y for q, r in enumerate(rs) for y in ([(None, False)] if q else []) + (r[x] or [])]
            owners[(b, k)] = dict(fw=cat(nr, 1) if 'fw' in t['dirs'] else None, bw=cat(nr[::-1], 2) if 'bw' in t['dirs'] else None, guide=g, runs=runs)
            stats['level-2 links with a new course (part)'] += 1
            continue
        if not g: stats['level-2 link with an unreadable member'] += 1; continue
        ka, kb = (nkey(x) for x in (t.get('nodes') or (None, None)))
        res = course_whole(g, None, None, t['dirs'], used.get(ka), used.get(kb))
        for dr in t['dirs']:
            if res.get(dr):
                f_, l_ = first_last(res[dr])
                if dr == 'fw': used[ka].add(f_) if ka else None; used[kb].add(l_) if kb else None
                else: used[kb].add(f_) if kb else None; used[ka].add(l_) if ka else None
        if any(res[dr] is None for dr in t['dirs']):
            stats['level-2 link without a course'] += 1; log('  level 2: no course for', b[1], k, [dr for dr in t['dirs'] if res[dr] is None],
                                                              'ends near', len(net.near(g[0], 150)), len(net.near(g[-1], 150)))
            if os.environ.get('L2_DIAG'):
                for dr in t['dirs']:
                    if res[dr] is None: log('    ', dr, net.diag(g if dr == 'fw' else g[::-1]))
                if os.environ.get('L2_DIAG') == 'dump':
                    import pickle
                    pickle.dump(dict(links=links, by_node=by_node, pos=pos, t=t, hs=used.get(ka), he=used.get(kb)),
                                open('l2diag_%d_%d.pkl' % (b[1], k), 'wb'), protocol=4)
            failed.add((b, k)); continue
        owners[(b, k)] = dict(fw=res.get('fw'), bw=res.get('bw'), guide=g)
        stats['level-2 links with a new course'] += 1
    force = set(); ends = set()
    for o in owners.values():
        for p in (o['fw'] or [], o['bw'] or []):
            force |= {i for i, r in p if i is not None}
            # the ends of every stretch between jumps become level-1 nodes
            run = []
            for x in p + [(None, False)]:
                if x[0] is not None: run.append(x); continue
                if run:
                    i, r = run[0]; ends.add(links[i]['b'] if r else links[i]['a'])
                    i, r = run[-1]; ends.add(links[i]['a'] if r else links[i]['b'])
                run = []
    for bk in failed: owners[bk] = dict(fw=None, bw=None, guide=None, fail=True)
    return dict(owners=owners, force=force, ends=ends, stats=stats, failed=failed)


def lcs(a, b):
    """longest common subsequence of two lists, as index pairs"""
    n, m = len(a), len(b); T = [[0] * (m + 1) for _ in range(n + 1)]
    for i in range(n - 1, -1, -1):
        for j in range(m - 1, -1, -1):
            T[i][j] = T[i + 1][j + 1] + 1 if a[i] == b[j] else max(T[i + 1][j], T[i][j + 1])
    out = []; i = j = 0
    while i < n and j < m:
        if a[i] == b[j]: out.append((i, j)); i += 1; j += 1
        elif T[i + 1][j] >= T[i][j + 1]: i += 1
        else: j += 1
    return out


def to_level1(course, links, l1links, l1of, stats):
    """a detail course [(i, rev)] (None = jump) as the level-1 links it runs over: [(j, reversed)]"""
    out = []; run = []
    def flush():
        if not run: return
        j = run[0][0]; ms = l1links[j]['members']; got = [(i, r) for _, i, r in run]
        fwd = [(i, r) for i, r in ms]; bwd = [(i, not r) for i, r in ms[::-1]]
        if got == fwd: out.append((j, False))
        elif got == bwd: out.append((j, True))
        elif (l1links[j].get('kept') or l1links[j].get('flags')) and set(i for i, r in got) <= set(i for i, r in ms):
            # a level-1 link of a divided road: the course runs on one of its carriageways
            r0 = dict(ms)[got[0][0]] != got[0][1]; out.append((j, r0))
        else:
            stats['level-2 course over part of a level-1 link'] += 1
            r0 = dict(ms)[got[0][0]] != got[0][1]; out.append((j, r0))
    for i, r in course:
        if i is None: continue
        if i not in l1of: stats['level-2 course over a detail link outside level 1'] += 1; continue
        j = l1of[i][0]
        if run and run[-1][0] != j: flush(); run = []
        run.append((j, i, r))
    flush()
    # a level-1 link entered twice in a row (a jump back onto it) counts once
    ded = []
    for x in out:
        if not ded or ded[-1] != x: ded.append(x)
    return ded


def node_xy(M, p):
    h = M['hdr']; sh = h['shift']
    return (round((round(p[0] * fringe.U) - h['lon']) / (1 << sh)), round((round(p[1] * fringe.U) - h['lat']) / (1 << sh)))


def build(card, P2, owners, links, l1links, l1of, l1num, l1f2, inst1, stats, simplify):
    """the new level-2 blocks. owners: plan()['owners']; l1num[j] = (main, number); l1f2(j) = its f2;
    inst1[j] = [(main, number of its external there)]. Returns ({L2 block: model}, {j: list-2 value})"""
    import copy as _copy
    out = {b: _copy.deepcopy(M) for b, M in P2.items()}
    kids = {b: [card.key_block(hd[:8]) for hd, tl, pay in M['s2']] for b, M in P2.items()}
    def nb(b, ni):
        s3 = P2[b].get('s3', []); return card.key_block(s3[ni - 1][0][:8]) if 1 <= ni <= len(s3) else None
    par = {}; ours = {m for m, k in l1num.values()}
    def seq_of(fwc, bwc):
        fw = to_level1(fwc, links, l1links, l1of, stats) if fwc is not None else None
        bw = to_level1(bwc, links, l1links, l1of, stats) if bwc is not None else None
        bwR = [(j, not r) for j, r in bw[::-1]] if bw is not None else None
        if fw is None: return once([(j, r, 0) for j, r in bwR])           # one-way against the link: listed in its direction
        if bwR is None or fw == bwR: return once([(j, r, 0) for j, r in fw])
        # a divided road: the forward carriageway's level-1 links carry 0x2000, the other's 0x4000
        seq = []; pi = pj = 0
        for ci, cj in lcs(fw, bwR) + [(len(fw), len(bwR))]:
            seq += [(j, r, 0x2000) for j, r in fw[pi:ci]] + [(j, r, 0x4000) for j, r in bwR[pj:cj]]
            if ci < len(fw): seq.append((*fw[ci], 0))
            pi, pj = ci + 1, cj + 1
        stats['level-2 links over divided roads'] += 1
        return once(seq)
    def once(seq):
        # a level-1 link is listed once (a course that crossed one twice listed 0x4001 twice, and its length twice)
        seen = set(); out = []
        for x in seq:
            if x[0] in seen: stats['level-1 link a level-2 course crossed twice (listed once)'] += 1; continue
            seen.add(x[0]); out.append(x)
        return out
    # A level-2 link's f2 adds up the members of all its instances (owner and copies) but those on the second
    # carriageway (0x4000) and level-1 copy instances (0x400, externals included): the copy's length is its
    # owner's, listed by another instance. On the card this gives 5538 of 5541 level-2 links (without leaving out
    # copies 4703); counted, the C-32 link 1540096:51, whose copy lists the level-1 copy of the owner's member,
    # came out twice its length.
    def counted(t): return not t & 0x4000 and not t & 0x400
    def kept_f2(m, t):
        try: return card.model(*m)['s5'][(t & 0x3ff) - 1][2]
        except Exception: return 0
    newf2 = {}                       # rebuilt instance (b, k): f2 of its part
    def part_f2(tb, tk):
        if (tb, tk) in newf2: return newf2[(tb, tk)]
        M2 = out.get(tb)
        if M2 is None:
            try: M2 = card.model(*tb)
            except Exception: return 0
        ks = [card.key_block(hd[:8]) for hd, tl, pay in M2['s2']]
        return sum(kept_f2(ks[ci - 1], t) for t, ci in members(M2['s5'][tk - 1]) if 1 <= ci <= len(ks) and counted(t))
    # the members of every rebuilt instance first: a level-2 link's length adds up the parts of all its instances
    # (owner and copies each list the members in their own level-2 block's area), so no instance may read another
    # one's old member numbers, which name other links in the regenerated main blocks
    parts_of = {}
    for (b, k), o in sorted(owners.items()):
        if o.get('fail'): continue
        l = out[b]['s5'][k - 1]
        if o.get('runs'): parts = [r if r[0] == 'keep' else ('new', seq_of(r[1], r[2])) for r in o['runs']]
        else: parts = [('new', seq_of(o['fw'], o['bw']))]
        parts_of[(b, k)] = parts
        seq = [x for r in parts if r[0] == 'new' for x in r[1]]
        # its part: the members it lists, those in its own level-2 block's area. A course runs between the level-2
        # link's nodes, so the owner's and a copy's rebuilt courses are the same whole course: counting each whole,
        # the A-3 between Requena and Buñol (owner 524288:307 and its copy) came out 39 km long instead of 15, and
        # the radio went round by Utiel to reach Requena from Valencia.
        own_ = set(kids[b])
        newf2[(b, k)] = (sum(l1f2(j) for j, r, fl in seq if counted(fl | l1num[j][1]) and l1num[j][0] in own_)
                         + sum(kept_f2(m, t) for r in parts if r[0] == 'keep' for m, t in r[1] if counted(t) and m in own_))
    for (b, k), o in sorted(owners.items()):
        M = out[b]; l = M['s5'][k - 1]
        if o.get('fail'):
            # no course: its old numbers in the regenerated main blocks name other links now; drop them (members
            # elsewhere stay). The level-2 link then has a gap there.
            L = dict(l[5]); ks = kids[b]
            keep = [(t, ci) for t, ci in members(l) if not (1 <= ci <= len(ks) and ks[ci - 1] in ours)]
            stats['level-2 members dropped (no course)'] += len(members(l)) - len(keep)
            if keep: L[3] = b''.join(struct.pack('<HH', t, ci) for t, ci in keep)
            else: L.pop(3, None)
            M['s5'][k - 1] = (l[0], l[1], l[2], l[3], sum(1 << x for x in L), L)
            continue
        parts = parts_of[(b, k)]        # runs: members in other main blocks kept, the runs in ours rebuilt
        own_k = set(kids[b])
        if o.get('runs'): stats['level-2 members kept (main blocks not regenerated here)'] += sum(len(r[1]) for r in parts if r[0] == 'keep')
        seq = [x for r in parts if r[0] == 'new' for x in r[1]]
        # the link's length: all its owner and copy parts (list 4 flags: owner 0, copy 0x400; externals, which
        # carry 0x800 or 0x1000 as well, list no course of their own). With only the owner's part, the level-2 link
        # over the A-22 east of Huesca, whose course lies in two level-2 blocks' areas, was 4 km long instead of 13.
        # Every owner and copy counts, rebuilt ones with their new members and the others with the card's: as only
        # level-1 owners count (counted), no level-1 link is counted twice. Counting only rebuilt copies, the level-2
        # link 425984:43 east of Lleida, whose owner lists level-1 copies and whose copy (not rebuilt) the owners,
        # came out 590 m long instead of 17 km.
        grp = [(b, k)] + [(nb(b, ni), t & 0x3ff) for t, ni in fringe.entries(l[5]) if t & 0x1c00 in (0, 0x400)]
        grp = [(tb, tk) for tb, tk in grp if tb is not None]
        kinds = {}
        for tb, tk in grp:
            M2 = out.get(tb)
            try: M2 = M2 or card.model(*tb); kinds[(tb, tk)] = M2['s5'][tk - 1][0] >> 13
            except Exception: kinds[(tb, tk)] = None
        # and the course's level-1 links in areas where the link has no instance (no instance lists them)
        def kids_of(tb):
            if tb in kids: return kids[tb]
            try: return [card.key_block(hd[:8]) for hd, tl, pay in card.model(*tb)['s2']]
            except Exception: return []
        inst_area = {m for tb, tk in grp if kinds[(tb, tk)] in (0, 4, 6) for m in kids_of(tb)}
        unlisted = sum(l1f2(j) for j, r, fl in seq if fl != 0x4000 and l1num[j][0] not in inst_area)
        if unlisted: stats['level-2 course parts in areas without an instance (counted)'] += 1
        f2 = min(0xffff, sum(part_f2(tb, tk) for tb, tk in grp if kinds[(tb, tk)] in (0, 4, 6)) + unlisted)
        # list 2 of a level-1 link names the level-2 link in its own main block's level-2 block: only the
        # instance whose area holds it can give the number. Set from every instance's whole course (owner and
        # copies each get the whole), the A-3 links east of Requena took their copy's number in the neighbouring
        # level-2 block, which in their own block is a link near Teruel.
        for j, r, fl in seq:
            if l1num[j][0] not in own_k: continue
            v = k | (0x8000 if r else 0)
            if par.setdefault(j, v) != v: stats['level-1 link in two level-2 links'] += 1
        def entries(blk):
            ks = kids[blk]; mem = b''; n = 0
            for r in parts:
                if r[0] == 'keep':
                    for m, t in r[1]:
                        if m in ks: mem += struct.pack('<HH', t, ks.index(m) + 1)
                    continue
                for j, rv, fl in r[1]:
                    m, num = l1num[j]
                    if m in ks: mem += struct.pack('<HH', num | (0x8000 if rv else 0) | fl, ks.index(m) + 1); n += 1
            return mem, n
        mem, n = entries(b)
        if n < len(seq):
            stats['level-2 owner members in another level-2 block\'s area'] += len(seq) - n
        L = dict(l[5])
        if mem: L[3] = mem
        else: L.pop(3, None); stats['level-2 owner without own members'] += 1
        pts = []
        for p in (o['fw'] if o['fw'] is not None else [(i, not r) for i, r in o['bw'][::-1]]):
            i, r = p
            if i is None: continue
            q = links[i]['pts'][::-1] if r else links[i]['pts']; pts += q if not pts else q[1:]
        sel = simplify(pts, 250.0)[1:-1] if len(pts) > 2 else []     # the card: a point every ~1.5 km
        if o.get('runs'): pass                                        # partly rebuilt: its old shape points stay
        elif sel: L[5] = b''.join(struct.pack('<hh', *node_xy(M, p)) for p in sel)
        else: L.pop(5, None)
        for x in (3, 5):
            stats[f'level-2 block {b[1]} list {x} bytes: old'] += len(l[5].get(x, b''))
            stats[f'level-2 block {b[1]} list {x} bytes: new'] += len(L.get(x, b''))
        M['s5'][k - 1] = (l[0], l[1], f2, l[3], sum(1 << x for x in L), L)
        stats['level-2 links rebuilt'] += 1
        # its instances in the other level-2 blocks
        for t, ni in fringe.entries(l[5]):
            tb = nb(b, ni)
            if tb not in out: stats['level-2 instance outside the rebuilt blocks'] += 1; continue
            M2 = out[tb]; tk = t & 0x3ff; l2 = M2['s5'][tk - 1]; kind = l2[0] >> 13; L2 = dict(l2[5])
            touches = any(kids[tb][ci - 1] in ours for u, ci in members(l2))
            if kind in (0, 4, 6):
                # an owner or copy: its members are its own (rebuilt as a target when they lie here); the length
                M2['s5'][tk - 1] = (l2[0], l2[1], f2, l2[3], l2[4], l2[5]); stats['level-2 instances: length updated'] += 1
            elif touches and not seq:
                L2.pop(3, None); stats['level-2 external of a link without a course'] += 1
                M2['s5'][tk - 1] = (l2[0], l2[1], l2[2], l2[3], sum(1 << x for x in L2), L2)
            elif touches:
                # an external: its member is the level-1 link (or that link's external) at the end it stands at
                ln = [i for i, r in enumerate(M2['s4']) for x in (r[4] or []) if x & 0x3ff == tk]
                p = fringe.node_pos(M2, ln[0]) if ln else None
                def endpt(j, r, last):
                    ms = l1links[j]['members']; i0, r0 = ms[0]; i1, r1 = ms[-1]
                    s_ = links[i0]['pts'][-1] if r0 else links[i0]['pts'][0]; e_ = links[i1]['pts'][0] if r1 else links[i1]['pts'][-1]
                    a_, b_ = (e_, s_) if r else (s_, e_)          # in the level-2 link's direction
                    return b_ if last else a_
                ends = [e for r in parts if r[0] == 'new' and r[1] for e in ((r[1][0][0], r[1][0][1], False), (r[1][-1][0], r[1][-1][1], True))]
                if not ends: continue
                j, r, last = min(ends, key=lambda e: metres(endpt(*e), p) if p else 0)
                if p and metres(endpt(j, r, last), p) > 300: stats['level-2 external far from this part (left)'] += 1; continue
                ks = kids[tb]; m, num = l1num[j]; ent = None
                if m in ks: ent = struct.pack('<HH', num | (0x8000 if r else 0), ks.index(m) + 1)
                else:
                    for m2, e2 in inst1.get(j, []):
                        if m2 in ks: ent = struct.pack('<HH', e2 | 0xc00 | (0x8000 if r else 0), ks.index(m2) + 1); break
                if ent: L2[3] = ent; stats['level-2 externals updated'] += 1
                else: L2.pop(3, None); stats['level-2 external without a level-1 instance'] += 1
                M2['s5'][tk - 1] = (l2[0], l2[1], l2[2], l2[3], sum(1 << x for x in L2), L2)
    return out, par


def steps(course, links):
    """[(i, rev, from node, to node)] of a course; a jump has i None"""
    out = []; at = None
    for i, r in course:
        if i is None: out.append((None, False, at, None)); continue
        a, b = (links[i]['b'], links[i]['a']) if r else (links[i]['a'], links[i]['b'])
        if out and out[-1][0] is None: out[-1] = (None, False, out[-1][2], a)
        out.append((i, r, a, b)); at = b
    return out


def dual_links(owners, links, by_node, sub, l1cand, pos, stats):
    """On a divided road the card's level-1 link holds both carriageways (members 0x2000 one way, 0x4000 the
    other). Build such links along the level-2 courses: between nodes both courses pass, where they part, one
    level-1 link with the forward carriageway's links and the other's (listed in the forward direction). They are
    cut where another level-1 road joins either carriageway, and stay within one main block.
    Returns ([dict(members, flags, a, b, main, dual=True)], alias {node of the other carriageway: node})"""
    out = []; alias = {}; used = set()
    def junction(n, own):
        return any(i in l1cand and i not in own for i, e in by_node[n])
    for key, o in sorted(owners.items()):
        if o['fw'] is None or o['bw'] is None: continue
        F = steps(o['fw'], links); B = steps([(i, (not r) if i is not None else r) for i, r in o['bw'][::-1]], links)
        fn = [F[0][2]] + [x[3] for x in F]; bn = [B[0][2]] + [x[3] for x in B]
        bpos = {n: q for q, n in enumerate(bn)}
        # nodes both carriageways pass, in order on both
        sync = []; last = -1
        for q, n in enumerate(fn):
            if n in bpos and bpos[n] > last: sync.append((q, bpos[n])); last = bpos[n]
        cuts = [(0, 0)] + [x for x in sync if x not in ((0, 0), (len(F), len(B)))] + [(len(F), len(B))]
        for (q0, p0), (q1, p1) in zip(cuts, cuts[1:]):
            fs, bs = F[q0:q1], B[p0:p1]
            if [(x[0], x[1]) for x in fs] == [(x[0], x[1]) for x in bs]: continue
            if not fs or not bs: continue
            if any(x[0] is None for x in fs + bs): stats['level-2 divided stretch not joined (jump)'] += 1; continue
            own = {x[0] for x in fs + bs}
            if own & used or any(links[i].get('raw') for i in own) or len({sub[links[i]['blk']] for i in own}) != 1:
                stats['level-2 divided stretch not joined'] += 1; continue
            # cut at junctions on either carriageway, pairing each with the nearest node of the other one
            fcut = [q for q in range(1, len(fs)) if junction(fs[q][2], own)]
            bcut = [q for q in range(1, len(bs)) if junction(bs[q][2], own)]
            pairs = set()
            for q in fcut:
                p = min(range(1, len(bs)), key=lambda p: metres(pos[bs[p][2]], pos[fs[q][2]]), default=None)
                if p is not None: pairs.add((q, p))
            for p in bcut:
                q = min(range(1, len(fs)), key=lambda q: metres(pos[fs[q][2]], pos[bs[p][2]]), default=None)
                if q is not None: pairs.add((q, p))
            ps = sorted(pairs); ok = [(0, 0)]
            for q, p in ps:
                if q > ok[-1][0] and p > ok[-1][1]: ok.append((q, p))
            ok.append((len(fs), len(bs)))
            for (a0, b0), (a1, b1) in zip(ok, ok[1:]):
                fp, bp = fs[a0:a1], bs[b0:b1]
                mem = [(x[0], x[1]) for x in fp] + [(x[0], x[1]) for x in bp]
                a, b = fp[0][2], fp[-1][3]
                if bp[0][2] != a: alias[bp[0][2]] = a
                if bp[-1][3] != b: alias[bp[-1][3]] = b
                # A junction left inside the link (two junctions of one carriageway nearest to the same node of the
                # other, so the cuts could not follow both) joins the nearer end: a link is entered only at its ends.
                # Near Marbella an exit left the second carriageway 300 m after the one the cut took, and the level-1
                # roads behind it could be left but not reached.
                for q in fcut:
                    if a0 < q < a1:
                        n = fs[q][2]; alias[n] = a if metres(pos[n], pos[a]) <= metres(pos[n], pos[b]) else b
                        stats['level-1 junctions inside a link over both carriageways joined to its end'] += 1
                for q in bcut:
                    if b0 < q < b1:
                        n = bs[q][2]; alias[n] = a if metres(pos[n], pos[a]) <= metres(pos[n], pos[b]) else b
                        stats['level-1 junctions inside a link over both carriageways joined to its end'] += 1
                out.append(dict(members=mem, flags=[0x2000] * len(fp) + [0x4000] * len(bp), a=a, b=b,
                                main=sub[links[fp[0][0]]['blk']], dual=True))
            used |= own; stats['level-2 divided stretches joined'] += 1
    stats['level-1 links holding both carriageways'] = len(out)
    return out, alias


def junction_alias(owners, targets, links, by_node, sub, pos, alias, fixed, stats, maxd=2500.0, node_main=None):
    """One level-1 node per level-2 node, as on the card.
    On the card every member chain of the level-2 links at a level-2 node ends at one level-1 node (596 of 596 in
    Catalonia), even at a grade-separated junction, where no detail node joins the roads: there the member lists
    skip the interchange (at L'Aldea the motorway's members end 500 m before the level-1 node and start again
    560 m after it, the access road's end 300 m before), and the radio fills the gap with detail links that are
    in no member list. Our level-1 nodes are detail nodes: the courses of the links at one level-2 node end at
    several, and the radio could not turn from one level-2 link to the next there (it left the motorway one
    junction late, or joined it one junction early and came back). Join those course ends into one level-1 node
    (the end nearest the level-2 node). Level-1 links between two joined ends become loops (the interchange)
    and are left out of level 1 (gen_region drops them).
    fixed: ends of level-1 links built already (kept, both carriageways): they can take others, not be joined.
    node_main: level-1 nodes that are no detail node (a kept link's end at the card's node) -> their main block
    (None: on a main border).
    Works on level-1 nodes (alias applied). Returns {level-1 node: level-1 node it joins}."""
    nodes = {t['key']: t.get('nodes') or (None, None) for t in targets}
    ends = collections.defaultdict(set)       # level-2 node -> course end nodes
    where = {}
    # one level-2 node can be stored in several level-2 blocks, at slightly different places: group within 50 m
    kgrid = collections.defaultdict(list)
    def nkey(p):
        c = (int(p[0] / 0.001), int(p[1] / 0.001))
        for gx in (c[0] - 1, c[0], c[0] + 1):
            for gy in (c[1] - 1, c[1], c[1] + 1):
                for k in kgrid.get((gx, gy), ()):
                    if metres(where[k], p) < 50: return k
        k = (round(p[0] * 1e5), round(p[1] * 1e5)); where[k] = p; kgrid[c].append(k); return k
    def real_ends(c):
        st = [x for x in steps(c, links) if x[0] is not None]      # a course with jumps: its first and last real nodes
        return (st[0][2], st[-1][3]) if st else (None, None)
    for key, o in owners.items():
        if o.get('fail') or o.get('runs') or key not in nodes: continue
        na, nb = nodes[key]
        for dr in ('fw', 'bw'):
            c = o.get(dr)
            if not c: continue
            first, last = real_ends(c)
            pa, pb = (na, nb) if dr == 'fw' else (nb, na)
            for n, p in ((first, pa), (last, pb)):
                if p is None or n is None or metres(pos[n], p) > maxd: continue
                ends[nkey(p)].add(alias.get(n, n))
    def main_of(n):
        if node_main and n in node_main: return node_main[n]
        ms = {sub[links[i]['blk']] for i, e in by_node.get(n, ())}
        return next(iter(ms)) if len(ms) == 1 else None
    out = {}; got = collections.Counter()
    for k in sorted(ends):
        ns = sorted((n for n in ends[k] if n not in out and n not in out.values()), key=str)
        if len(ns) < 2: continue
        p = where[k]; cand = [n for n in ns if main_of(n) is not None]
        if not cand: got['level-2 node ends not joined (all on a main border)'] += 1; continue
        rep = min(cand, key=lambda n: (n not in fixed, metres(pos[n], p), str(n)))
        m = main_of(rep)
        # Ends in another main block join too: the level-1 node is then on the border of both main blocks, each
        # holding its own links there (on the card the level-2 node at Huesca's A-23/A-22 junction is such a node
        # of two main blocks). Left apart, the courses ended 800 m from each other in the two blocks and the radio
        # could not step from the A-23's level-2 link to the A-22's at Huesca: it drove on 10 km, turned and
        # came back (Jaca -> Huesca 6 times the card's cost).
        join = [n for n in ns if n != rep and n not in fixed]
        got['level-2 node ends not joined (fixed)'] += len(ns) - 1 - len(join)
        got['course ends joined from another main block'] += sum(1 for n in join if main_of(n) != m)
        if not join: continue
        for n in join: out[n] = rep
        got['level-2 nodes with course ends joined into one level-1 node'] += 1; got['course ends joined'] += len(join)
    # a course whose both ends became one node would be a loop: undo those
    for key, o in owners.items():
        for dr in ('fw', 'bw'):
            c = o.get(dr)
            if not c or o.get('fail'): continue
            a, b = real_ends(c)
            if a is None: continue
            ra, rb = alias.get(a, a), alias.get(b, b); ra, rb = out.get(ra, ra), out.get(rb, rb)
            if ra == rb and alias.get(a, a) != alias.get(b, b):
                for n in (alias.get(a, a), alias.get(b, b)): out.pop(n, None)
                got['course ends not joined (both ends of one course)'] += 1
    stats.update(got)
    return out


def rehome(owners, links, sub, ranges, areas, maxlen=2000.0):
    """A road along the border of two main blocks' areas falls now in one, now in the other, and every change
    cuts its level-1 link (a level-1 link lies in one main block). The card keeps such a road in one block.
    Give a short stretch of a level-2 course that lies in another main block than the course on both sides of
    it the detail block of the link before it, if it lies in that block's coordinate range (ranges[block] =
    lon0, lat0, lon1, lat1). Also, a level-2 link lists only level-1 links of its own block's children
    (areas[level-2 block] = set of main blocks): a stretch of its course in another main block moves to the
    detail block of the nearest link of the course that lies in one of them. Returns the number of links moved."""
    moved = 0
    def fits(tb, ir):
        r = ranges.get(tb)
        return r is not None and all(r[0] < p[0] < r[2] and r[1] < p[1] < r[3] for i in ir for p in links[i]['pts'])
    for _ in range(5):
        n0 = moved
        for o in owners.values():
            for course in (o['fw'], o['bw']):
                if not course: continue
                ids = [i for i, r in course if i is not None]
                runs = []
                for i in ids:
                    m = sub[links[i]['blk']]
                    if runs and runs[-1][0] == m: runs[-1][1].append(i)
                    else: runs.append((m, [i]))
                for q in range(1, len(runs) - 1):
                    (mp, ip), (m, ir), (mn, inn) = runs[q - 1], runs[q], runs[q + 1]
                    if mp != mn or mp == m: continue
                    if sum(links[i]['len'] for i in ir) > maxlen or any(links[i].get('raw') for i in ir): continue
                    tb = links[ip[-1]]['blk']
                    if not fits(tb, ir): continue
                    for i in ir: links[i]['blk'] = tb; moved += 1
                # The same at the course's ends: a level-2 owner lists level-1 links of one main block only (card: 2,585
                # owners, no exception), so the card's level-2 node lies on the main blocks' border. At San Pedro the
                # last 74 m of the A-397 before the A-7 junction fell in the Marbella main block: the Ronda block then
                # had no level-1 link up to the node of the A-7 level-2 link, and the search near Ronda got onto level 2
                # only on the A-397 link, paying its 42 km again.
                if len(runs) >= 2:
                    for (m, ir), (mn, inn), at in ((runs[0][0], runs[0][1]), runs[1], 0), ((runs[-1][0], runs[-1][1]), runs[-2], -1):
                        lr = sum(links[i]['len'] for i in ir)
                        if m == mn or lr > maxlen or lr >= sum(links[i]['len'] for i in inn) or any(links[i].get('raw') for i in ir): continue
                        tb = links[inn[at]]['blk']
                        if not fits(tb, ir): continue
                        for i in ir: links[i]['blk'] = tb; moved += 1
                        break
        if moved == n0: break
    for (b, k), o in owners.items():
        ok = areas.get(b, set())
        for course in (o['fw'], o['bw']):
            ids = [i for i, r in (course or []) if i is not None]
            for q, i in enumerate(ids):
                if sub[links[i]['blk']] in ok or links[i].get('raw'): continue
                near = sorted((abs(q2 - q), i2) for q2, i2 in enumerate(ids) if sub[links[i2]['blk']] in ok)
                for d, i2 in near:
                    if fits(links[i2]['blk'], [i]): links[i]['blk'] = links[i2]['blk']; moved += 1; break
    return moved


_L3_NATIVE_ANOM = {}


def _l3_blocks_and_groups(rnw_card):
    """Level-3 blocks of nav00001.dat: those whose section-2 children are themselves blocks of
    nav00001.dat (level-2 blocks' section-2 children are level-1 main blocks outside nav00001.dat).
    Returns (blocks {P: model}, header lon/lat {P: (lon, lat)}, list-4 instance groups [(P, k), ...])."""
    _, H, _ = rnw_card.file(L2FILE)
    blocks = {}; hls = {}
    for P, h in sorted(H.items()):
        if 5 not in h['secs'] or 2 not in h['secs']: continue
        M = rnw_card.model(L2FILE, P)
        if not M.get('s5'): continue
        kids = [rnw_card.key_block(hd[:8]) for hd, tl, pay in M.get('s2', [])]
        if kids and all(k and k[0] == L2FILE for k in kids):
            blocks[P] = M; hls[P] = (h['lon'], h['lat'])
    parent = {}
    def find(x):
        parent.setdefault(x, x)
        while parent[x] != x: parent[x] = parent[parent[x]]; x = parent[x]
        return x
    for P in blocks:
        M = blocks[P]
        s3k = [rnw_card.key_block(hd[:8]) for hd, tl, pay in M.get('s3', [])]
        for k in range(1, len(M['s5']) + 1): find((P, k))
        for k, l in enumerate(M['s5'], 1):
            b4 = l[5].get(4, b'')
            for q in range(0, len(b4), 4):
                t, ni = struct.unpack_from('<HH', b4, q)
                if 1 <= ni <= len(s3k) and s3k[ni - 1] and s3k[ni - 1][0] == L2FILE:
                    tp = s3k[ni - 1][1]; tk = t & 0x3ff
                    if tp in blocks and 1 <= tk <= len(blocks[tp]['s5']):
                        ra, rb = find((P, k)), find((tp, tk))
                        if ra != rb: parent[rb] = ra
    gr = collections.defaultdict(list)
    for P in blocks:
        for k in range(1, len(blocks[P]['s5']) + 1): gr[find((P, k))].append((P, k))
    return blocks, hls, list(gr.values())


def _l3_group_member_sum(mems, blocks, child_model_fn, key_block_fn):
    """Card rule for a level-3 link's f2: sum of member level-2 f2 over its instances (kinds 0/4/6),
    leaving out list-3 entries with flags 0x4000 or 0x400 and non-kind-0 member links."""
    s = 0
    for ip, ik in mems:
        M = blocks[ip]; l = M['s5'][ik - 1]
        if l[0] >> 13 not in (0, 4, 6): continue
        kids = [key_block_fn(hd[:8]) for hd, tl, pay in M.get('s2', [])]
        b3 = l[5].get(3, b'')
        for q in range(0, len(b3), 4):
            t, ci = struct.unpack_from('<HH', b3, q)
            if not (1 <= ci <= len(kids)): continue
            m = kids[ci - 1]
            if not m or m[0] != L2FILE: continue
            mm = child_model_fn(m)
            kk = t & 0x3ff
            if not mm or not (1 <= kk <= len(mm.get('s5', []))): continue
            ml = mm['s5'][kk - 1]
            if (t & 0x4000) or (t & 0x400) or ml[0] >> 13 != 0: continue
            s += ml[2]
    return s


def _native_l3_anomalous(pristine_ibe):
    """{(block header (lon, lat), owner k)} of level-3 groups on the untouched card whose f2 differs
    from their member sum (3 groups on IBE). Keyed by header lon/lat + owner link index, not page,
    so page moves do not matter."""
    if pristine_ibe in _L3_NATIVE_ANOM: return _L3_NATIVE_ANOM[pristine_ibe]
    import gen_region as _gr
    import rnwdec2 as _r2
    old_d, old_r2 = _gr.D, _r2.D
    try:
        _gr.D = pristine_ibe; _r2.D = pristine_ibe
        pc = _gr.Card()
        blocks, hls, groups = _l3_blocks_and_groups(pc)
        anom = set()
        for mems in groups:
            own = [x for x in mems if blocks[x[0]]['s5'][x[1] - 1][0] >> 13 == 0]
            if len(own) != 1: continue
            op, ok = own[0]; of2 = blocks[op]['s5'][ok - 1][2]
            if not of2: continue
            if _l3_group_member_sum(mems, blocks, lambda m: pc.model(*m) if m else None, pc.key_block) != of2:
                anom.add((hls[op], ok))
    finally:
        _gr.D, _r2.D = old_d, old_r2
    _L3_NATIVE_ANOM[pristine_ibe] = anom
    return anom


def l3_f2_block_patches(card, l2blocks, stats):
    """In-place byte patches for level-3 link f2 in nav00001.dat after level-2 f2 changes.

    Returns {P_l3: patched_block_bytes_of_len_w0}. Only the f2 u16 of level-3 links (kinds 0/4/6)
    changes; list 3, list 4, nodes and block size stay byte-identical to the card/input, so block
    keys do not change and relink never moves a level-3 block. Native card exceptions keep their f2.
    Level-2 member f2 come from l2blocks (already rebuilt by level2.build for this chunk) and from
    the input card for level-2 blocks not rebuilt in this chunk."""
    pristine = os.environ.get('OPELNAVI_PRISTINE_IBE') or os.path.join(navpaths.DATA, 'unpacked', navpaths.CARD, 'cryptnav', 'data', 'data', 'rnw', 'CCP', 'IBE')
    native_anom = set()
    if os.path.isdir(pristine):
        native_anom = _native_l3_anomalous(pristine)
    blocks, hls, groups = _l3_blocks_and_groups(card)
    if not blocks: return {}
    def child_model(m):
        if not m: return None
        if m in l2blocks: return l2blocks[m]
        return card.model(*m)
    d, H, span = card.file(L2FILE)
    out = {}; o5_of = {}; n_groups = 0; n_updated = 0; n_patched_links = 0
    for mems in groups:
        own = [x for x in mems if blocks[x[0]]['s5'][x[1] - 1][0] >> 13 == 0]
        if len(own) != 1: continue
        op, ok = own[0]
        if not blocks[op]['s5'][ok - 1][2]: continue
        if (hls[op], ok) in native_anom:
            stats['level-3 native f2 exceptions left unchanged'] += 1; continue
        n_groups += 1
        nf = min(0xffff, _l3_group_member_sum(mems, blocks, child_model, card.key_block))
        if nf <= 0: continue
        chg = False
        for ip, ik in mems:
            l = blocks[ip]['s5'][ik - 1]
            if (l[0] >> 13) not in (0, 4, 6) or l[2] == nf: continue
            if ip not in out:
                w0 = struct.unpack_from('<H', d, ip)[0]
                out[ip] = bytearray(d[ip:ip + w0])
                b0 = out[ip]
                toff = struct.unpack_from('<H', b0, 0x18)[0]; mask = struct.unpack_from('<H', b0, 0x16)[0]
                bits = [x for x in range(16) if (mask >> x) & 1]
                o5_of[ip] = struct.unpack_from('<H', b0, toff + 4 * bits.index(5))[0]
            b = out[ip]
            struct.pack_into('<H', b, o5_of[ip] + 12 * (ik - 1) + 4, nf)
            n_patched_links += 1; chg = True
        if chg: n_updated += 1
    stats['level-3 groups checked for f2 sync'] = n_groups
    stats['level-3 groups with f2 resynced to members'] = n_updated
    stats['level-3 f2 link words patched'] = n_patched_links
    return {P: bytes(b) for P, b in out.items()}


def l1_list2_from_l2(l2models, get_main, key_block_fn, stats=None):
    """Card rule for list 2 of level-1 member instances (verified 16,129/16,129 on IBE card, 0 exceptions):
    for each member entry (t, ci) in list 3 of a level-2 instance (b, k) of kind 0/4/6 in l2models, the
    level-1 instance (m = kids[b][ci-1], k1 = t & 0x3ff) in child main block m carries list 2 =
    k | (0x400 if the L2 instance's kind is 4/6 else 0) | (t & 0x8000)  (2 bytes).

    l2models: {(L2FILE, P): model} of level-2 blocks (rebuilt and/or from the input card).
    get_main(m) -> parsed model of main block m (or None). key_block_fn(hd8) -> block key tuple.
    Returns {(m_file, m_P): {k1 (1-based): new_u16}} for kind-0/4 L1 instances whose list 2 should change
    or be added. When an L1 instance is listed by several L2 instances (never on card; level2 can produce
    overlapping courses), keeps its current list-2 k if one candidate has it, else prefers an L2 owner
    (kinds 0 before copy kinds 4/6) and lowest k. list 3 and f2 are not touched."""
    cand = collections.defaultdict(list)
    for (bf, b), M2 in l2models.items():
        if M2 is None: continue
        kids = [key_block_fn(hd[:8]) for hd, tl, pay in M2.get('s2', [])]
        for k, l in enumerate(M2.get('s5', []), 1):
            pkl2 = l[0] >> 13
            if pkl2 not in (0, 4, 6): continue
            b3 = l[5].get(3, b'')
            for q in range(0, len(b3), 4):
                t, ci = struct.unpack_from('<HH', b3, q)
                if not (1 <= ci <= len(kids)) or not kids[ci - 1]: continue
                m = kids[ci - 1]; k1 = t & 0x3ff
                val = (k | (0x400 if pkl2 in (4, 6) else 0) | (t & 0x8000)) & 0xffff
                cand[(m, k1)].append((0 if pkl2 == 0 else 1, k, val))
    out = {}; n_multi = 0; n_add = 0
    for (m, k1), lst in cand.items():
        if not m or not m[0]: continue
        try: M1 = get_main(m)
        except Exception: M1 = None
        if M1 is None or not (1 <= k1 <= len(M1.get('s5', []))): continue
        l1 = M1['s5'][k1 - 1]
        if (l1[0] >> 13) not in (0, 4): continue
        if len(lst) > 1: n_multi += 1
        cur_b2 = l1[5].get(2, b'')
        cur_v = struct.unpack('<H', cur_b2[:2])[0] if len(cur_b2) == 2 else None
        pick = None
        if cur_v is not None:
            samek = [x for x in lst if (x[2] & 0x3ff) == (cur_v & 0x3ff)]
            if samek: pick = min(samek, key=lambda x: (x[0], x[1]))
        if pick is None: pick = min(lst, key=lambda x: (x[0], x[1]))
        nv = pick[2]
        if cur_b2 != struct.pack('<H', nv):
            out.setdefault(m, {})[k1] = nv
            if cur_v is None: n_add += 1
    if stats is not None:
        stats['level-1 instances listed by several level-2 list 3 (list 2 collision)'] = n_multi
        stats['level-1 member list 2 added where missing'] = n_add
    return out
