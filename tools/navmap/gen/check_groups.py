"""Offline check of link instance groups (what the radio's item check 0x34c744 needs).

Every copy/external link (f0 top bits != 0) must be named by the list4 of some own link (that is how the radio
gives it an identity); every list4 entry must point to an existing link; the 0x400 flag must say whether the
target is a copy (set) or the original (clear). Level-1 main blocks and detail blocks are checked alike.

Level-1 parents (lists 2 and 3), as on the card: a detail link listed in list 3 of a level-1 instance (owner, copy
or external) of its own main block carries list 2 = that instance's number | the instance kind's flags (as in
list 4) | the member entry's bits 13-15; no detail link is a member twice; an own link with list 2 is a member.

python check_groups.py [gen dir] [tile ids, default the Tortosa ones and their neighbours]
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_region as g
from blockmodel import parse
from rnwdec2 import all_blocks, blocks_of, D

gen = sys.argv[1] if len(sys.argv) > 1 and os.path.isdir(sys.argv[1]) else None
card = g.Card()
base = ['nav29317.dat', 'nav29367.dat', 'nav29090.dat']   # Tortosa test area; a generated set: its own files
if gen and os.path.exists(os.path.join(gen, 'gen.pkl')):
    import pickle
    base = sorted({f for f, P in pickle.load(open(os.path.join(gen, 'gen.pkl'), 'rb'))['inset']})
files = set(base)
for f in base:
    dd, hs = all_blocks(f)
    for h in hs:
        if 3 in h['secs']:
            so, sc = h['secs'][3]
            for i in range(sc):
                fb = card.key_block(bytes(dd[h['P'] + so + 24 * i:h['P'] + so + 24 * i + 8]))[0]
                if fb and fb != 'nav00001.dat': files.add(fb)
files = sorted(files); print('files', files, flush=True)
models = {}
for f in files:
    src = os.path.join(gen, f) if gen and os.path.exists(os.path.join(gen, f)) else os.path.join(D, f)
    d = open(src, 'rb').read()
    hs = blocks_of(d)
    Ps = sorted(h['P'] for h in hs) + [len(d)]
    for h in hs:
        if 5 not in h['secs']: continue
        P = h['P']
        try: models[(f, P)] = parse(d[P:Ps[Ps.index(P) + 1]])
        except Exception as e: print('parse failed', f, P, e)
named = collections.defaultdict(list); bad = collections.Counter(); ex = collections.defaultdict(list)
def nb(M, i): return card.key_block(M['s3'][i - 1][0][:8]) if 1 <= i <= len(M.get('s3', [])) else (None, None)
for b, M in models.items():
    for k, l in enumerate(M['s5'], 1):
        bb = l[5].get(4, b'')
        for j in range(len(bb) // 4):
            t, ni = struct.unpack_from('<HH', bb, 4 * j); tb = nb(M, ni)
            if tb not in models:
                if tb[0] is None: bad['entry to unknown neighbour index'] += 1; ex['unknown nb'].append((b, k))
                continue                                    # outside the loaded set
            T = models[tb]; tk = t & 0x3ff
            if not 1 <= tk <= len(T['s5']): bad['entry index out of range'] += 1; ex['range'].append((b, k, tb, tk)); continue
            tkind = T['s5'][tk - 1][0] >> 13
            if bool(t & 0x400) != (tkind != 0): bad['0x400 flag does not match target kind'] += 1; ex['flag'].append((b, k, tb, tk, hex(t), tkind))
            if l[0] >> 13 == 0: named[(tb, tk)].append((b, k))
for b, M in models.items():
    for k, l in enumerate(M['s5'], 1):
        if l[0] >> 13 and not named.get((b, k)):
            # instance whose original lies outside the files we look at cannot be checked
            outside = [nb(M, ni) for t, ni in (struct.unpack_from('<HH', l[5].get(4, b''), 4 * j) for j in range(len(l[5].get(4, b'')) // 4)) if not t & 0x400]
            if outside and all(o not in models for o in outside): continue
            bad['copy/external not named by any own link'] += 1; ex['unnamed'].append((b, k, hex(l[0])))
# node arms carry the link's kind in bits 10-11 (own 0, copy 0x800, external 0xc00) and own links come first in
# section 5: no exception on the card
for b, M in models.items():
    ks = [l[0] >> 13 for l in M['s5']]
    if 0 in ks and any(k for k in ks[:ks.count(0)]): bad['block with copies or externals before its own links'] += 1; ex['order'].append(b)
    for i, r in enumerate(M.get('s4') or []):
        for t in r[4] or []:
            k = t & 0x3ff
            if not 1 <= k <= len(ks): continue
            want = 0 if ks[k - 1] == 0 else 0x800 if ks[k - 1] in (4, 6) else 0xc00
            if t & 0xc00 != want: bad['node arm whose bits 10-11 do not match the link kind'] += 1; ex['arm bits'].append((b, i, hex(t), ks[k - 1]))
# groups (instances connected through list 4) must describe one physical link: on the card every member has the
# owner's class byte (3 exceptions in 150,342 groups), a copy has the owner's length and one-way bits, and an
# external has one local node
par = {}
def find(x):
    while par.setdefault(x, x) != x: par[x] = par[par[x]]; x = par[x]
    return x
for b, M in models.items():
    for k, l in enumerate(M['s5'], 1):
        bb = l[5].get(4, b'')
        for j in range(len(bb) // 4):
            t, ni = struct.unpack_from('<HH', bb, 4 * j); tb = nb(M, ni)
            if tb in models and 1 <= (t & 0x3ff) <= len(models[tb]['s5']): par[find((b, k))] = find((tb, t & 0x3ff))
groups = collections.defaultdict(list)
for x in list(par): groups[find(x)].append(x)
for g_ in groups.values():
    L = {x: models[x[0]]['s5'][x[1] - 1] for x in g_}
    own = [x for x in g_ if L[x][0] >> 13 == 0]
    if len(own) != 1: continue
    o = L[own[0]]
    for x in g_:
        l = L[x]; kind = l[0] >> 13
        if l[0] & 0xff != o[0] & 0xff: bad['group member with another class than its owner'] += 1; ex['class'].append((x, own[0]))
        if kind in (4, 6) and l[2] != o[2]: bad['copy with another length than its owner'] += 1; ex['length'].append((x, own[0]))
        if kind in (4, 6) and l[1] & 0x30 != o[1] & 0x30: bad['copy with other one-way bits than its owner'] += 1; ex['oneway'].append((x, own[0]))
# a copy's node has as many arms as its owner's node at that end (6,834 of 6,834 copy nodes around Tortosa): the
# search expands whichever instance holds the link's slot, so an arm missing at a copy node is a road it never takes
for g_ in groups.values():
    own = [x for x in g_ if models[x[0]]['s5'][x[1] - 1][0] >> 13 == 0]
    if len(own) != 1: continue
    O = models[own[0][0]]; ok_ = own[0][1]
    oarms = {fl & 0x8000: len(O['s4'][i][4] or []) for i, r in enumerate(O['s4']) for fl in (r[4] or []) if fl & 0x3ff == ok_ and not fl & 0x400}
    for x in g_:
        M = models[x[0]]
        if M['s5'][x[1] - 1][0] >> 13 not in (4, 6): continue
        for i, r in enumerate(M['s4']):
            for fl in r[4] or []:
                if fl & 0x3ff == x[1] and fl & 0xc00 != 0xc00 and (fl & 0x8000) in oarms:
                    n, no = len(r[4]), oarms[fl & 0x8000]
                    if n < no: bad['copy node with fewer arms than the owner node'] += 1; ex['copy node fewer'].append((x, i, n, no))
                    elif n > no: bad['copy node with more arms than the owner node'] += 1; ex['copy node more'].append((x, i, n, no))
for b, M in models.items():
    arms = collections.Counter(x & 0x3ff for r in M['s4'] for x in (r[4] or []) if x & 0xc00 == 0xc00)
    for k, n in arms.items():
        if n > 1 and 1 <= k <= len(M['s5']) and M['s5'][k - 1][0] >> 13 in (5, 7):
            bad['external with more than one local node'] += 1; ex['two nodes'].append((b, k))
# level-1 parents: list 3 of every level-1 instance against list 2 of its members
import relink
hi = relink.tile_files(navpaths.RNW)
def child(hd): fl, sid = struct.unpack_from('<II', hd[:8]); return (hi.get(sid >> 16), fl >> 12 << 12)
l23 = collections.Counter()
for m, M in models.items():
    if not M.get('s2'): continue
    kids = [child(hd) for hd, tl, pay in M['s2']]
    memof = {}
    for p, l in enumerate(M['s5'], 1):
        b3 = l[5].get(3, b''); pk = l[0] >> 13
        kf = 0 if pk == 0 else 0x400 if pk in (4, 6) else 0x400 | (0x800 if 2 in l[5] else 0x1000)
        for q in range(len(b3) // 4):
            t, ci = struct.unpack_from('<HH', b3, 4 * q)
            kb = kids[ci - 1] if 1 <= ci <= len(kids) else None
            if kb not in models: l23['member in a block not loaded'] += 1; continue
            C = models[kb]; k = t & 0x3ff
            if not 1 <= k <= len(C['s5']): bad['level-1 member out of range'] += 1; ex['member range'].append((m, p, kb, k)); continue
            if (kb, k) in memof: bad['detail link member of two level-1 links'] += 1; ex['member twice'].append((m, p, kb, k))
            memof[(kb, k)] = p
            d = C['s5'][k - 1]
            if bool(t & 0x400) != (d[0] >> 13 != 0): bad['member 0x400 flag does not match the detail kind'] += 1; ex['member flag'].append((m, p, kb, k))
            if 2 not in d[5]: bad['level-1 member without list 2'] += 1; ex['member no list2'].append((m, p, kb, k)); continue
            v = struct.unpack_from('<H', d[5][2])[0]
            if v & 0x1fff != p | kf: bad['level-1 member whose list 2 names another link'] += 1; ex['member list2'].append((m, p, kb, k, hex(v), hex(p | kf)))
            elif (v ^ t) & 0x8000: bad['level-1 member whose list 2 direction differs'] += 1; ex['member dir'].append((m, p, kb, k))
            elif (v ^ t) & 0x6000: l23['carriageway bits differ (card: both-carriageway pairs)'] += 1
            else: l23['member and list 2 agree'] += 1
    for kb in kids:
        if kb not in models: continue
        C = models[kb]
        for k, d in enumerate(C['s5'], 1):
            if 2 not in d[5]: continue
            v = struct.unpack_from('<H', d[5][2])[0]; p = v & 0x3ff
            if not 1 <= p <= len(M['s5']): bad['list 2 out of range'] += 1; ex['list2 range'].append((m, kb, k, hex(v))); continue
            if d[0] >> 13 == 0 and memof.get((kb, k)) != p: bad['own link with list 2 but not a member'] += 1; ex['list2 not member'].append((m, kb, k, hex(v)))
            pk = M['s5'][p - 1][0] >> 13
            kf = 0 if pk == 0 else 0x400 if pk in (4, 6) else 0x400 | (0x800 if 2 in M['s5'][p - 1][5] else 0x1000)
            if v & 0x1c00 != kf: bad['list 2 flags do not match the level-1 instance kind'] += 1; ex['list2 flags'].append((m, kb, k, hex(v)))
print('level-1 parents', dict(l23))
print('blocks', len(models), dict(bad))
byblk = collections.Counter(x[0] for x in ex['unnamed'])
print('unnamed by block (top):', byblk.most_common(12))
for kname, v in ex.items(): print(kname, v[:4] if not kname.startswith('copy node') else v[:40])
for kname in ('copy node fewer', 'copy node more'):
    if ex.get(kname): print(kname, 'by level:', dict(collections.Counter('level 1' if models[x[0][0]].get('s2') else 'detail' for x in ex[kname])))
if gen and os.path.exists(os.path.join(gen, 'gen.pkl')):
    _G = pickle.load(open(os.path.join(gen, 'gen.pkl'), 'rb')); _mv = _G.get('moves') or {}
    _ins = {(f, _mv.get((f, P), P)) for f, P in list(_G['inset']) + list(_G['mains'])}
    for kname in ('copy node fewer', 'copy node more'):
        if ex.get(kname): print(kname, 'copy block regenerated:', dict(collections.Counter(x[0][0] in _ins for x in ex[kname])))
