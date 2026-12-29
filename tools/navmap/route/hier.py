"""Hierarchical routing like the radio: detail links only inside the blocks the radio selected
(level-0 set of its glue area), level-1 links (as chains of their detail members) everywhere."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import os, sys, heapq, struct
from l1_expand import blk, expand_dir
_mcache = {}
def macros(c, l1_blocks):
    """level-1 links of the given blocks -> {start node root: [(first state, states, cost, l1 key, rev)]}"""
    out = {}
    canon = lambda k: c.alias.get(k, k)
    for f, P in l1_blocks:
        if (f, P) not in _mcache:
            d, h = blk(f, P); n = h['secs'][5][1]; ms = []
            for k in range(1, n + 1):
                for rev in (0, 1):
                    try: mem = [canon(kk) for kk, dr in expand_dir((f, P, k), rev)]
                    except Exception: continue
                    if not mem or any(m not in c.L or c.L[m]['speed'] is None for m in mem): continue
                    ms.append(((f, P, k), rev, mem))
            _mcache[(f, P)] = ms
        for key, rev, mem in _mcache[(f, P)]:
            best = None
            for d0 in (0, 1):
                ch = chain(c, mem, d0)
                if ch and (best is None or ch[1] < best[1]): best = ch
            if not best: continue
            st, cost = best
            start = c.root[c.L[st[0][0]]['a'] if st[0][1] == 0 else c.L[st[0][0]]['b']]
            out.setdefault(start, []).append((st[0], st, cost, key, rev))
    return out
def _gap(c, src, targets, limit=120.0, max_links=12):
    """cheapest detail moves from state src to any state in targets (turns and bans respected)."""
    pq = [(0.0, 0, src)]; best = {src: 0.0}; prev = {src: None}
    while pq:
        cc, n, st = heapq.heappop(pq)
        if cc > best[st]: continue
        if st in targets and st != src:
            path = []; x = st
            while x != src: path.append(x); x = prev[x]
            return path[::-1], cc
        if n >= max_links: continue
        k, dr = st; l = c.L[k]; node = c.root[l['b'] if dr == 0 else l['a']]
        for k2, d2 in c.at[node]:
            if k2 == k or c.banned(node, k, k2): continue
            s2 = (k2, d2); nc = cc + c.turn(node, k, dr, k2, d2) + (0 if s2 in targets else c.cost(k2))
            if nc <= limit and nc < best.get(s2, 1e18): best[s2] = nc; prev[s2] = st; heapq.heappush(pq, (nc, n + 1, s2))
    return None
def _gaps_all(c, src, targets, limit=180.0, max_links=20):
    """all states in targets reachable from src through a few detail links: {state: (path, cost)}"""
    pq = [(0.0, 0, src)]; best = {src: 0.0}; prev = {src: None}; out = {}
    while pq:
        cc, n, st = heapq.heappop(pq)
        if cc > best[st]: continue
        if st in targets and st != src:
            path = []; x = st
            while x != src: path.append(x); x = prev[x]
            out[st] = (path[::-1], cc); continue
        if n >= max_links: continue
        k, dr = st; l = c.L[k]; node = c.root[l['b'] if dr == 0 else l['a']]
        for k2, d2 in c.at[node]:
            if k2 == k or c.banned(node, k, k2): continue
            s2 = (k2, d2); nc = cc + c.turn(node, k, dr, k2, d2) + c.cost(k2)
            if nc <= limit and nc < best.get(s2, 1e18): best[s2] = nc; prev[s2] = st; heapq.heappush(pq, (nc, n + 1, s2))
    return out
def chain(c, mem, d0):
    """detail states of a level-1 link's members, starting with mem[0] in direction d0; gaps in the
    member list are filled with the cheapest detail connection. Returns (states, cost incl. inner turns)."""
    l0 = c.L[mem[0]]
    if not (l0['fwd'] if d0 == 0 else l0['bwd']): return None
    st = [(mem[0], d0)]; cost = c.cost(mem[0])
    for m in mem[1:]:
        lm = c.L[m]; targets = {(m, d) for d, ok in ((0, lm['fwd']), (1, lm['bwd'])) if ok}
        g = _gap(c, st[-1], targets)
        if not g: return None
        path, gc = g
        st += path; cost += gc + c.cost(m)
    return st, cost
def route_h(c, o, t, k0, kt, d0, detail_blocks, l1_blocks, dbg=None):
    """Dijkstra over (link, dir) states; detail moves only inside detail_blocks, level-1 chains anywhere."""
    M = macros(c, l1_blocks); allowed = set(detail_blocks)
    # a link may exist in several overlapping blocks (aliases): usable if any copy is in a selected block
    okl = {k for k in c.L if (k[0], k[1]) in allowed} | {b for a, b in c.alias.items() if (a[0], a[1]) in allowed}
    inside = okl.__contains__
    firsts = {m[0] for v in M.values() for m in v}
    class _T:
        def __contains__(self, x):   # ends at the start node of a level-1 link, or is a usable detail link
            l = c.L[x[0]]; return x[0] in okl or c.root[l['b'] if x[1] == 0 else l['a']] in M
    firsts_or_inside = _T()
    pq = []; best = {}; prev = {}
    for dr, ok in ((0, c.L[k0]['fwd']), (1, c.L[k0]['bwd'])):
        if d0 is not None and dr != d0: continue
        if ok: best[(k0, dr)] = c.cost(k0) / 2; prev[(k0, dr)] = (None, None); heapq.heappush(pq, (best[(k0, dr)], (k0, dr)))
    st = None
    while pq:
        cc, st = heapq.heappop(pq)
        if cc > best.get(st, 1e18): continue
        k, dr = st
        if k == kt: break
        l = c.L[k]; node = c.root[l['b'] if dr == 0 else l['a']]; outs = c.at[node]
        for k2, dr2 in outs:
            if not inside(k2): continue
            if k2 == k and len(outs) > 1 and not c.uturn_ok(node, k): continue
            if c.banned(node, k, k2): continue
            nc = cc + c.cost(k2) + c.turn(node, k, dr, k2, dr2); s2 = (k2, dr2)
            if nc < best.get(s2, 1e18): best[s2] = nc; prev[s2] = (st, None); heapq.heappush(pq, (nc, s2))
        if prev[st][1]:   # arrived by a level-1 link: connector links (in no member list) to the next level-1 link or detail area
            for s2, (gp, gc) in _gaps_all(c, st, firsts_or_inside).items():
                nc = cc + gc
                if nc < best.get(s2, 1e18): best[s2] = nc; prev[s2] = (st, (gp, ('gap',), 0)); heapq.heappush(pq, (nc, s2))
        for first, sts, mc, key, rev in M.get(node, ()):
            if c.banned(node, k, first[0]): continue
            nc = cc + c.turn(node, k, dr, *first) + mc; s2 = sts[-1]
            if nc < best.get(s2, 1e18): best[s2] = nc; prev[s2] = (st, (sts, key, rev)); heapq.heappush(pq, (nc, s2))
    else:
        if dbg is not None: dbg['best'] = best
        return None
    if dbg is not None: dbg['best'] = best
    path = []; l1 = []; x = st
    while x:
        p, mac = prev[x]
        if mac:
            path += mac[0][::-1]
            if mac[1] != ('gap',): l1.append((mac[1], mac[2]))
        else: path.append(x)
        x = p
    path.reverse(); l1.reverse()
    return dict(time=cc - c.cost(kt) / 2, path=path, l1=l1)
