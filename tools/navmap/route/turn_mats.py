"""Turn geometry matrices (node record type 0x0f) of every node of card_graph.pkl:
matrix[in arm][out arm] = turn cost in seconds (0 straight, 3 slight, 5 right, 10 left, 90 U-turn),
arms in the node's list order. Checked against the radio's own route times."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, pickle, collections
from rnwdec2 import all_blocks
from nodeinfo import node_records
from turns import node_extra
OUT = os.path.join(navpaths.ROUTE_OUT, 'turn_mats.pkl')
if __name__ == '__main__':
    g = pickle.load(open(os.path.join(navpaths.ROUTE_OUT, 'card_graph.pkl'), 'rb'))
    want = collections.defaultdict(set)
    for f, P, i in g['arms']: want[f].add(P)
    mats = {}
    for f, pages in want.items():
        d, hs = all_blocks(f)
        for h in hs:
            if h['P'] not in pages: continue
            for r in node_records(d, h):
                if r['n'] != 3: continue
                for typ, pl in node_extra(d, h['P'], *r['pairs'][0]):
                    if typ == 0x0f:
                        # header: u8 arms, u8 scale; cost = value << scale seconds (checked against
                        # the radio, including values >= 128: 152 << 1 = 304 s).
                        n, fl = pl[0], pl[1]
                        mats[(f, h['P'], r['i'])] = [[v << fl for v in pl[2 + a * n:2 + (a + 1) * n]]
                                                     for a in range(n)]
    pickle.dump(mats, open(OUT, 'wb'))
    # turns whose raw value has bit 7 set (meaning not confirmed): (node, in arm, out arm, raw, scale)
    odd = []
    for f, pages in want.items():
        d, hs = all_blocks(f)
        for h in hs:
            if h['P'] not in pages: continue
            for r in node_records(d, h):
                if r['n'] != 3: continue
                for typ, pl in node_extra(d, h['P'], *r['pairs'][0]):
                    if typ == 0x0f:
                        n, fl = pl[0], pl[1]
                        for a in range(n):
                            for b in range(n):
                                v = pl[2 + a * n + b]
                                if v >= 128 and a != b: odd.append(((f, h['P'], r['i']), a, b, v, fl))
    pickle.dump(odd, open(OUT.replace('turn_mats', 'turn_bit7'), 'wb'))
    print('bit-7 turns', len(odd))
    vals = collections.Counter(v for m in mats.values() for row in m for v in row)
    print('nodes with matrix', len(mats), 'of', len(g['arms']), 'values', dict(vals))
