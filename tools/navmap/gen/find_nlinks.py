"""Which blocks (generated dir first, then original card) have exactly N links? python find_nlinks.py <gen dir> N [link k]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, pickle
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_region as g
from blockmodel import parse
from rnwdec2 import all_blocks, D
card = g.Card(); gen, N = sys.argv[1], int(sys.argv[2]); K = int(sys.argv[3]) if len(sys.argv) > 3 else None
files = ['nav00001.dat'] + sorted(f for f in os.listdir(D) if f.startswith('nav29'))
for f in files:
    src = os.path.join(gen, f) if os.path.exists(os.path.join(gen, f)) else os.path.join(D, f)
    d = open(src, 'rb').read()
    try: dd, hs = all_blocks(f)
    except Exception: continue
    Ps = sorted(h['P'] for h in hs) + [len(d)]
    for h in hs:
        P = h['P']; span = Ps[Ps.index(P) + 1] - P
        try: M = parse(d[P:P + span])
        except Exception: continue
        if len(M.get('s5', [])) == N:
            print('gen' if src.startswith(gen) else 'orig', f, P, hex(M['hdr']['mask']))
            if K:
                l = M['s5'][K - 1]; print('   link', K, [hex(x) for x in l[:5]], {b: (v.hex() if isinstance(v, bytes) else v) for b, v in l[5].items() if b in (2, 3, 4)})
                for t, ni in [struct.unpack_from('<HH', l[5].get(4, b''), 4 * i) for i in range(len(l[5].get(4, b'')) // 4)]:
                    print('     ->', hex(t), card.key_block(M['s3'][ni - 1][0][:8]) if 1 <= ni <= len(M['s3']) else ni)
