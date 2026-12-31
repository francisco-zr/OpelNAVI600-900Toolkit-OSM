"""U-turn cost per link, as the radio computes it (search loop 0x2f9828..): a table in the route
profile at +0xd4 indexed by road class (f0 & 7) + 8 * (not urban), urban = f1 bit 6. The values come from the
radio's registry (radio_settings.uturn_table: 180 s for every class; the constructors' defaults were 90-120).
Writes uturn.pkl {link key: seconds}."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, pickle
from l1_expand import blk
from xjoin import link_rec
import radio_settings
TABLE = radio_settings.uturn_table()
def uturn_cost(f0, f1): return radio_settings.uturn_cost(f0, f1, TABLE)
if __name__ == '__main__':
    g = pickle.load(open(os.path.join(navpaths.ROUTE_OUT, 'card_graph.pkl'), 'rb'))
    out = {}
    for k in g['links']:
        d, h = blk(k[0], k[1]); r = link_rec(d, h, k[2]); out[k] = uturn_cost(r[0], r[1])
    pickle.dump(out, open(os.path.join(navpaths.ROUTE_OUT, 'uturn.pkl'), 'wb'))
    import collections; print(len(out), collections.Counter(out.values()))
