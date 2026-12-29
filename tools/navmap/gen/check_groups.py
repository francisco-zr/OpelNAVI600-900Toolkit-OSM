"""Offline check of link instance groups (what the radio's item check 0x34c744 needs).

Every copy/external link (f0 top bits != 0) must be named by the list4 of some own link (that is how the radio
gives it an identity); every list4 entry must point to an existing link; the 0x400 flag must say whether the
target is a copy (set) or the original (clear). Level-1 main blocks and detail blocks are checked alike.

python check_groups.py [gen dir] [tile ids, default the Tortosa ones and their neighbours]
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_region as g
from blockmodel import parse
from rnwdec2 import all_blocks, D

gen = sys.argv[1] if len(sys.argv) > 1 and os.path.isdir(sys.argv[1]) else None
card = g.Card()
base = ['nav29317.dat', 'nav29367.dat', 'nav29090.dat']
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
    try: dd, hs = all_blocks(f)
    except Exception: continue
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
print('blocks', len(models), dict(bad))
byblk = collections.Counter(x[0] for x in ex['unnamed'])
print('unnamed by block (top):', byblk.most_common(12))
for kname, v in ex.items(): print(kname, v[:4])
