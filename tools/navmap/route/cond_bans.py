"""Conditional turn bans (node record type 0x8077) of every node of card_graph.pkl:
node -> list of (set of (in arm, out arm), condition bytes hex). Layout as 0x77: u8 arms, bit set
(LSB first, bit = in*arms + out), then 4 condition bytes (the firmware evaluates them with the date
and time, 0x187664)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, pickle, collections
from rnwdec2 import all_blocks
from nodeinfo import node_records
from turns import node_extra
OUT = os.path.join(navpaths.ROUTE_OUT, 'cond_bans.pkl')
if __name__ == '__main__':
    g = pickle.load(open(os.path.join(navpaths.ROUTE_OUT, 'card_graph.pkl'), 'rb'))
    want = collections.defaultdict(set)
    for f, P, i in g['arms']: want[f].add(P)
    out = collections.defaultdict(list); conds = collections.Counter()
    for f, pages in want.items():
        d, hs = all_blocks(f)
        for h in hs:
            if h['P'] not in pages: continue
            for r in node_records(d, h):
                if r['n'] != 3: continue
                for typ, pl in node_extra(d, h['P'], *r['pairs'][0]):
                    if typ == 0x8077:
                        n = pl[0]; nb = (n * n + 7) // 8
                        bits = int.from_bytes(pl[1:1 + nb], 'little')
                        cond = pl[len(pl) - 4:].hex()
                        out[(f, h['P'], r['i'])].append(({(i, j) for i in range(n) for j in range(n) if bits >> (i * n + j) & 1}, cond, pl.hex()))
                        conds[cond] += 1
    pickle.dump(dict(out), open(OUT, 'wb'))
    print('nodes with 0x8077', len(out), 'records', sum(conds.values()))
    print('condition bytes (last 4):', conds.most_common(15))
