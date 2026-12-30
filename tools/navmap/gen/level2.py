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

    def path(s, starts, ends, guide, maxdev=600.0):
        """cheapest walk over detail links from starts {node: cost} to ends {node: cost}; a link costs its length,
        weighted by how far it lies from the guide polyline. Returns [(link id, reversed)] or None"""
        dev = {}; L = s.links
        def cost(i):
            if i not in dev:
                pts = sample(L[i]['pts'], 25.0); d = sum(fringe.poly_dist(p, guide) for p in pts) / len(pts)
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


def guide_of(card, kids, l):
    """the old course of a level-2 link, in its direction: the detail links its level-1 members stand for (on a
    divided road, the carriageway used in that direction). Level-1 nodes lie near, not on, the detail nodes."""
    g = []
    for t, ci in members(l):
        m = kids[ci - 1]; M1 = card.model(*m); l1 = M1['s5'][(t & 0x3ff) - 1]
        k1 = [card.key_block(hd[:8]) for hd, tl, pay in M1['s2']]
        ms = members(l1)
        ms = [(u, c) for u, c in ms if not u & (0x2000 if t & 0x8000 else 0x4000)]
        if t & 0x8000: ms = [(u ^ 0x8000, c) for u, c in ms[::-1]]
        for u, c in ms:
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
            if l[0] >> 13 or not any(kids[ci - 1] in mains for t, ci in members(l)): continue
            g = guide_of(card, kids, l)
            # one-way: 0x10 = only in the link's direction, 0x20 = only against it
            dirs = ('fw',) if l[1] & 0x10 else ('bw',) if l[1] & 0x20 else ('fw', 'bw')
            out.append(dict(key=(b, k), guide=g, dirs=dirs))
    return P2, out


def heading(a, b):
    k = math.cos(math.radians(a[1])); return math.atan2(b[1] - a[1], (b[0] - a[0]) * k)


def course_ends(targets):
    """(point, heading) at both ends of every level-2 link's old course"""
    pts = []
    for t in targets:
        g = t['guide']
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


def plan(P2, targets, links, by_node, pos, log=print):
    """the detail course of every level-2 link in targets, over the new detail network.
    Returns dict(owners={(L2 block, k): dict(fw=[(i, rev)], bw=...)}, force=set of detail links, ends=set of nodes):
    force/ends must become level-1 links/nodes. A link id None in a course is a jump (see Detail.path)."""
    net = Detail(links, by_node, pos)
    owners = {}; stats = collections.Counter()
    for t in targets:
        g = t['guide']; b, k = t['key']
        if not g: stats['level-2 link with an unreadable member'] += 1; continue
        st = {n: 10 * d for d, n in net.near(g[0], 40)}; en = {n: 10 * d for d, n in net.near(g[-1], 40)}
        res = {}
        for dr in t['dirs']:
            s0, e0, gg = (st, en, g) if dr == 'fw' else (en, st, g[::-1])
            p = net.path(s0, e0, gg)
            if p == []:                                    # both ends at one node: a short link, go round it
                p = net.path(s0, {n: c for n, c in e0.items() if n not in s0}, gg)
            res[dr] = p
        if any(res[dr] is None for dr in t['dirs']):
            stats['level-2 link without a course'] += 1; log('  level 2: no course for', b[1], k, [dr for dr in t['dirs'] if res[dr] is None]); continue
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
    return dict(owners=owners, force=force, ends=ends, stats=stats)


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
    for (b, k), o in sorted(owners.items()):
        M = out[b]; l = M['s5'][k - 1]
        fw = to_level1(o['fw'], links, l1links, l1of, stats) if o['fw'] is not None else None
        bw = to_level1(o['bw'], links, l1links, l1of, stats) if o['bw'] is not None else None
        bwR = [(j, not r) for j, r in bw[::-1]] if bw is not None else None
        if fw is None: seq = [(j, r, 0) for j, r in bwR]                  # one-way against the link: listed in its direction
        elif bwR is None or fw == bwR: seq = [(j, r, 0) for j, r in fw]
        else:
            # a divided road: the forward carriageway's level-1 links carry 0x2000, the other's 0x4000
            seq = []; pi = pj = 0
            for ci, cj in lcs(fw, bwR) + [(len(fw), len(bwR))]:
                seq += [(j, r, 0x2000) for j, r in fw[pi:ci]] + [(j, r, 0x4000) for j, r in bwR[pj:cj]]
                if ci < len(fw): seq.append((*fw[ci], 0))
                pi, pj = ci + 1, cj + 1
            stats['level-2 links over divided roads'] += 1
        f2 = min(0xffff, sum(l1f2(j) for j, r, fl in seq if fl != 0x4000))
        for j, r, fl in seq:
            v = k | (0x8000 if r else 0)
            if par.setdefault(j, v) != v: stats['level-1 link in two level-2 links'] += 1
        def entries(blk):
            ks = kids[blk]; mem = b''; n = 0
            for j, r, fl in seq:
                m, num = l1num[j]
                if m in ks: mem += struct.pack('<HH', num | (0x8000 if r else 0) | fl, ks.index(m) + 1); n += 1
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
        if sel: L[5] = b''.join(struct.pack('<hh', *node_xy(M, p)) for p in sel)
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
            if kind in (4, 6):
                if touches:
                    mem2, n2 = entries(tb)
                    if mem2: L2[3] = mem2
                    else: L2.pop(3, None)
                M2['s5'][tk - 1] = (l2[0], l2[1], f2, l2[3], sum(1 << x for x in L2), L2); stats['level-2 copies updated'] += 1
            elif touches:
                # an external: its member is the level-1 link (or that link's external) at the end it stands at
                ln = [i for i, r in enumerate(M2['s4']) for x in (r[4] or []) if x & 0x3ff == tk]
                p = fringe.node_pos(M2, ln[0]) if ln else None
                def endpt(j, r, last):
                    ms = l1links[j]['members']; i0, r0 = ms[0]; i1, r1 = ms[-1]
                    s_ = links[i0]['pts'][-1] if r0 else links[i0]['pts'][0]; e_ = links[i1]['pts'][0] if r1 else links[i1]['pts'][-1]
                    a_, b_ = (e_, s_) if r else (s_, e_)          # in the level-2 link's direction
                    return b_ if last else a_
                ends = [(seq[0][0], seq[0][1], False), (seq[-1][0], seq[-1][1], True)]
                j, r, last = min(ends, key=lambda e: metres(endpt(*e), p) if p else 0)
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
                out.append(dict(members=mem, flags=[0x2000] * len(fp) + [0x4000] * len(bp), a=a, b=b,
                                main=sub[links[fp[0][0]]['blk']], dual=True))
            used |= own; stats['level-2 divided stretches joined'] += 1
    stats['level-1 links holding both carriageways'] = len(out)
    return out, alias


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
