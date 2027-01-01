"""Level-1 strong connectivity over a whole tree, as the radio's search sees it.

The radio searches level 1 from both ends and does not drop back to the detail level, so a level-1 node that cannot
reach the rest of level 1 (or cannot be reached from it) gives "no route" (state 9 -> 6, no speed lookups) for trips
that need level 1 there. gen_region.py's pocket filter works inside one chunk and takes the chunk border as open;
this checks the joined network.

The graph is built the way the search walks it, not by positions:
  - a link is the instance group of its owner: a copy or external names its owner in list 4 (the entry with none of
    the bits 0x1c00, whose section-3 neighbour gives the owner's block);
  - a node record of any block joins the link ends it names (arm bit 15: the record is the link's end node);
  - a link goes from its start to its end, the other way, or both (owner's f1 bits 4-5); links with f1 bits 11-12
    set are never searched and are left out.

python l1_scc.py <rnw dir> <plan.json> [moves.json] [lon,lat[,km] ...]
  main blocks: the plan's chunks (block names after moves.json, when given; for the card: the plan's names)
  prints the strongly connected components; for each point, the level-1 nodes near it outside the largest one
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, struct, collections, math
from multiprocessing import Pool
from blockmodel import parse
import fringe

RNW = None; BY_HI = None


def init(r):
    global RNW, BY_HI
    RNW = r; BY_HI = {}
    for f in os.listdir(r):
        if f.startswith('nav') and f.endswith('.dat') and f != 'nav_root.dat':
            with open(os.path.join(r, f), 'rb') as fh: BY_HI[struct.unpack('<I', fh.read(4))[0] >> 16] = f


def key_block(k):
    flags, sid = struct.unpack('<II', k[:8])
    f = BY_HI.get(sid >> 16)
    return '%s:%d' % (f, flags >> 12 << 12) if f else None


def block_data(name):
    """the block's owners as (link id, one-way bits) and its node records as (position, [(link id, end)])"""
    f, P = name.split(':'); P = int(P)
    with open(os.path.join(RNW, f), 'rb') as fh:
        fh.seek(P); M = parse(fh.read(0x10000))
    nb = [key_block(e[0][:8]) for e in M.get('s3', [])]
    gid = {}; owners = []; stats = collections.Counter(); l2 = []
    for k, l in enumerate(M['s5'], 1):
        f0, f1, L = l[0], l[1], l[5]
        if f1 & 0x1800 == 0x1800: stats['closed'] += 1; continue
        if f0 >> 13 == 0:
            gid[k] = (name, k); owners.append(((name, k), f1 & 0x30))
            if 2 in L: l2.append((name, k))
            continue
        own = None
        if 4 in L:
            for j in range(0, len(L[4]), 4):
                e, n = struct.unpack_from('<HH', L[4], j)
                if not e & 0x1c00 and 1 <= n <= len(nb) and nb[n-1]: own = (nb[n-1], e & 0x3ff); break
        if own: gid[k] = own
        else: stats['instance without owner'] += 1
    nodes = []
    for i, r in enumerate(M['s4']):
        ends = [(gid[x & 0x3ff], 'b' if x & 0x8000 else 'a') for x in r[4] or [] if x & 0x3ff in gid]
        if ends: nodes.append((fringe.node_pos(M, i), ends))
    return owners, nodes, stats, [(g, name, k) for k, g in gid.items()], l2


def sccs(nodes, out_adj):
    """iterative Tarjan"""
    index = {}; low = {}; on = set(); st = []; comps = []; c = 0
    for s in nodes:
        if s in index: continue
        work = [(s, iter(out_adj.get(s, ())))]; index[s] = low[s] = c; c += 1; st.append(s); on.add(s)
        while work:
            v, it = work[-1]
            for w in it:
                if w not in index:
                    index[w] = low[w] = c; c += 1; st.append(w); on.add(w); work.append((w, iter(out_adj.get(w, ())))); break
                elif w in on: low[v] = min(low[v], index[w])
            else:
                work.pop()
                if work: low[work[-1][0]] = min(low[work[-1][0]], low[v])
                if low[v] == index[v]:
                    comp = []
                    while True:
                        w = st.pop(); on.discard(w); comp.append(w)
                        if w == v: break
                    comps.append(comp)
    return comps


def main():
    rnw, plan = sys.argv[1], json.load(open(sys.argv[2]))
    rest = sys.argv[3:]; moves = []
    if rest and rest[0].endswith('.json'): moves = json.load(open(rest.pop(0)))
    def current(name):
        f, P = name.split(':'); P = int(P)
        for step in moves: P = step.get('%s:%d' % (f, P), P)
        return '%s:%d' % (f, P)
    names = [current(m) for c in plan for m in c['mains']]
    close = '--close' in rest
    if close: rest.remove('--close')
    owners = {}; node_recs = []; stats = collections.Counter(); inst = collections.defaultdict(list); l2 = set()
    with Pool(8, initializer=init, initargs=(rnw,)) as p:
        for ow, nd, st, ins, l2b in p.imap_unordered(block_data, names, chunksize=8):
            owners.update(ow); node_recs += nd; stats.update(st); l2 |= set(l2b)
            for g, name, k in ins: inst[g].append((name, k))
    parent = {}
    def root(q):
        parent.setdefault(q, q)
        while parent[q] != q: parent[q] = parent[parent[q]]; q = parent[q]
        return q
    for p_, ends in node_recs:
        r0 = root(ends[0])
        for e in ends[1:]:
            r = root(e)
            if r != r0: parent[r] = r0
    pos = {}
    for p_, ends in node_recs: pos.setdefault(root(ends[0]), p_)
    adj = collections.defaultdict(set); nodes = set(); missing = 0
    for g, ow in owners.items():
        if (g, 'a') not in parent or (g, 'b') not in parent: missing += 1; continue
        a, b = root((g, 'a')), root((g, 'b')); nodes |= {a, b}
        if ow != 0x20: adj[a].add(b)
        if ow != 0x10: adj[b].add(a)
    comps = sorted(sccs(sorted(nodes, key=str), adj), key=len, reverse=True)
    big = set(comps[0])
    print('level-1 links', len(owners), 'without both end nodes', missing, dict(stats))
    print('nodes', len(nodes), 'components', len(comps), 'largest', len(big), 'next sizes', [len(c) for c in comps[1:10]])
    comp_of = {n: i for i, c in enumerate(comps) for n in c}
    if close:
        # keep the largest strongly connected component of each weakly connected one (the mainland, each island);
        # every path there and back between two of its nodes stays inside it, so closing the rest keeps it whole
        wpar = {}
        def wroot(q):
            wpar.setdefault(q, q)
            while wpar[q] != q: wpar[q] = wpar[wpar[q]]; q = wpar[q]
            return q
        for a in adj:
            for b in adj[a]:
                ra, rb = wroot(a), wroot(b)
                if ra != rb: wpar[ra] = rb
        keep = {}
        for i, c in enumerate(comps):
            w = wroot(c[0])
            if w not in keep: keep[w] = i          # comps are sorted largest first
        kept = lambda n: comp_of[n] == keep[wroot(n)]
        shut = collections.Counter(); patch = collections.defaultdict(list)
        for g in owners:
            if (g, 'a') not in parent: continue
            a, b = root((g, 'a')), root((g, 'b'))
            if kept(a) and kept(b) and comp_of[a] == comp_of[b]: continue
            if g in l2: shut['left open: level-2 member'] += 1; continue
            shut['level-1 links closed'] += 1
            for name, k in inst[g]: patch[name.split(':')[0]].append((int(name.split(':')[1]), k))
        for f, lst in patch.items():
            fp = os.path.join(rnw, f); d = bytearray(open(fp, 'rb').read())
            for P, k in lst:
                mask, toff = struct.unpack_from('<HH', d, P + 0x16); bits = [x for x in range(16) if mask >> x & 1]
                o, n = struct.unpack_from('<HH', d, P + toff + 4 * bits.index(5))
                q = P + o + 12 * (k - 1) + 2; f1 = struct.unpack_from('<H', d, q)[0]
                struct.pack_into('<H', d, q, f1 | 0x1800); shut['instances patched'] += 1
            open(fp + '.tmp', 'wb').write(d); os.replace(fp + '.tmp', fp)
        print('close:', dict(shut), 'files', len(patch))
    for spec in rest:
        v = [float(x) for x in spec.split(',')]; x, y = v[0], v[1]; km = v[2] if len(v) > 2 else 15
        dist = lambda q: math.hypot((q[0] - x) * 111 * math.cos(math.radians(y)), (q[1] - y) * 111)
        near = [n for n in nodes if n in pos and dist(pos[n]) <= km]
        bad = [n for n in near if n not in big]
        print(f'near {x},{y} ({km} km): level-1 nodes {len(near)}, outside the largest component {len(bad)}')
        byc = collections.Counter(comp_of[n] for n in bad)
        for ci, cnt in byc.most_common(6):
            c = comps[ci]; cs = set(c)
            outs = sum(1 for n in c for w in adj.get(n, ()) if w in big)
            ins = sum(1 for n in big for w in adj.get(n, ()) if w in cs) if len(c) < 300 else '?'
            print(f'   component {ci}: {len(c)} nodes (links into the largest {outs}, out of it {ins}), e.g.',
                  [tuple(round(t, 5) for t in pos[n]) for n in c if n in pos][:3])


if __name__ == '__main__':
    main()
