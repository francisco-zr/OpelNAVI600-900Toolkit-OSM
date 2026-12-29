"""Build a turn-aware routing graph from the card's detail road blocks (scratch)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, math, collections, pickle
from rnwdec2 import D, all_blocks, nodes
from shapes2 import link_shapes
from names import link_names, link_attrs
from nodeinfo import node_records
from turns import node_extra
from xjoin import link_rec, link_lists, neighbours2
BB = (0.40, 40.68, 0.70, 40.92)
UNIT = 2.39  # metres per length unit (256 coordinate units)
# Per-class average speeds (km/h) from nav_root.dat record 0x16, Spain entry:
# (in town, out of town) for routing class = low nibble of f0.
CARD_SPEEDS = [(100, 110), (50, 80), (40, 70), (30, 50), (20, 40), (13, 25), (5, 10), (5, 10)]
def speed(f0, f1):
    if f1 >> 11 & 1: return None                  # pedestrian / steps
    urban = f1 >> 6 & 1
    return CARD_SPEEDS[f0 & 0x7][0 if urban else 1]
def build():
    blocks = {}   # (file, P) -> dict
    for f in sorted(os.listdir(D)):
        if not f.startswith('nav') or f == 'nav_root.dat': continue
        d, hs = all_blocks(f)
        for h in hs:
            if h['mask'] == 0x53f or 8 not in h['secs'] or 4 not in h['secs'] or 5 not in h['secs']: continue
            ns = nodes(d, h)
            if any(BB[0] <= x <= BB[2] and BB[1] <= y <= BB[3] for x, y in ns): blocks[(f, h['P'])] = (d, h, ns)
    parent = {}
    def find(a):
        while parent.get(a, a) != a:
            parent[a] = parent.get(parent[a], parent[a]); a = parent[a]
        return a
    def union(a, b): parent[find(a)] = find(b)
    links = {}      # (file,P,k) -> dict(a, b, len, speed, oneway, shape, name)
    arms = {}       # (file,P,node) -> [(link_id or ('ext', file,P,k2), endflag)]
    bans = {}       # (file,P,node) -> set((i,j))
    ext_pending = []
    for (f, P), (d, h, ns) in blocks.items():
        recs = node_records(d, h)
        shapes = {l['k']: l['line'] for l in link_shapes(d, h, 8)}
        nb = neighbours2(d, h)
        for r in recs:
            ao, ac = r['pairs'][-1]; adj = struct.unpack_from(f'<{ac}H', d, P + ao)
            nid = (f, P, r['i']); al = []
            for x in adj:
                k = x & 0x3ff; f0 = link_rec(d, h, k)[0]
                if f0 >> 13 == 7:   # external link -> neighbour real link
                    ll = link_lists(d, h, k).get(4)
                    if ll:
                        k2, ni = ll[0]; f2, P2 = nb[ni - 1] if 1 <= ni <= len(nb) else (None, None)
                        al.append((('ext', f2, P2, k2), x >> 15)); ext_pending.append((nid, f2, P2, k2))
                    else: al.append((None, x >> 15))
                else: al.append(((f, P, k), x >> 15))
            arms[nid] = al
            if r['n'] == 3:
                for typ, pl in node_extra(d, P, *r['pairs'][0]):
                    if typ == 0x77 and pl[0] == len(adj):
                        n = pl[0]; bits = int.from_bytes(pl[1:1 + (n * n + 7) // 8], 'little')
                        bans[nid] = {(i, j) for i in range(n) for j in range(n) if bits >> (i * n + j) & 1}
        ends = collections.defaultdict(dict)
        for nid, al in arms.items():
            if nid[:2] != (f, P): continue
            for ref, e in al:
                if ref and ref[0] != 'ext': ends[ref[2]][e] = nid
        for k, e in ends.items():
            if 0 not in e or 1 not in e: continue
            f0, f1, f2, f3, mask, off = link_rec(d, h, k)
            sp = speed(f0, f1)
            nm = [t for g in link_names(d, h, k) if g for _, t in g]
            links[(f, P, k)] = dict(a=e[0], b=e[1], len=max(f2, 1) * UNIT, speed=sp, fwd=not (f1 >> 5 & 1), bwd=not (f1 >> 4 & 1),
                                    shape=shapes.get(k), name=nm[0] if nm else None, cls=f0 & 0xff,
                                    restricted=any((t, s_) == (8, 116) for t, s_, v in link_attrs(d, h, k)))
    # duplicated border links: list bit 4 (link, neighbour) with the same length -> alias
    alias = {}
    for (f, P), (d, h, ns) in blocks.items():
        if 3 not in h['secs']: continue
        nb = neighbours2(d, h)
        for k in range(1, h['secs'][5][1] + 1):
            if (f, P, k) not in links: continue
            ll = link_lists(d, h, k).get(4)
            if not ll: continue
            v, ni = ll[0]
            if not 1 <= ni <= len(nb): continue
            other = (nb[ni - 1][0], nb[ni - 1][1], v & 0x3ff)
            lo = links.get(other)
            if not lo or round(lo['len'] / UNIT) != round(links[(f, P, k)]['len'] / UNIT): continue
            me = links[(f, P, k)]
            pa = lambda n: blocks[(n[0], n[1])][2][n[2]]
            d2 = lambda p, q: (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2
            if d2(pa(me['a']), pa(lo['a'])) + d2(pa(me['b']), pa(lo['b'])) <= d2(pa(me['a']), pa(lo['b'])) + d2(pa(me['b']), pa(lo['a'])):
                union(me['a'], lo['a']); union(me['b'], lo['b'])
            else:
                union(me['a'], lo['b']); union(me['b'], lo['a'])
            canon = min((f, P, k), other)
            alias[max((f, P, k), other)] = canon
    # merge border nodes: our node == end node of neighbour link nearest to it
    merged = 0
    for nid, f2, P2, k2 in ext_pending:
        lk = links.get((f2, P2, k2))
        if not lk: continue
        f_, P_, i_ = nid; x, y = blocks[(f_, P_)][2][i_]
        best = min((lk['a'], lk['b']), key=lambda m: (blocks[(m[0], m[1])][2][m[2]][0] - x) ** 2 + (blocks[(m[0], m[1])][2][m[2]][1] - y) ** 2)
        union(nid, best); merged += 1
    pos = {nid: blocks[(nid[0], nid[1])][2][nid[2]] for nid in arms}
    return dict(links=links, arms=arms, bans=bans, find=find, parent=parent, pos=pos, merged=merged, alias=alias)
if __name__ == '__main__':
    g = build()
    print('aliases', len(g['alias']), 'links', len(g['links']), 'nodes', len(g['arms']), 'border merges', g['merged'], 'nodes with turn bans', sum(1 for v in g['bans'].values() if v))
    g.pop('find')
    pickle.dump(g, open(os.path.join(navpaths.ROUTE_OUT, 'card_graph.pkl'), 'wb'))
