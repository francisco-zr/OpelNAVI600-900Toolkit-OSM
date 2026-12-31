"""Split the car roads of whole countries into geographic cells on disk, and load any region from them.

python osm_cells.py <celldir> <pbf> [<pbf> ...]      # one pass per file (Spain, Portugal, Andorra, Gibraltar)
python osm_cells.py <celldir> --add <pbf> ...           # files that do not overlap the others (Canary Islands)
python osm_cells.py <celldir> --region lon0 lat0 lon1 lat1 <out.pkl>

osm_extract.py keeps a whole bounding box in memory; the Iberian peninsula is about 65 times the Tortosa test
area (around 95 million road nodes), which does not fit. Here every car way goes, with its node ids and
coordinates, to each CELL x CELL degree cell it touches (cell files <celldir>/c_<x>_<y>.pkl, a series of pickled
batches). Turn restrictions go to <celldir>/restrictions.pkl. load_region() gives the same dict as
osm_extract.py (nodes, ways, restrictions) for any box, so gen_region.py runs on it unchanged.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, pickle, math, collections, glob
from osm_extract import CAR, KEEP

CELL = 0.5


def cell_of(lon, lat): return int(math.floor(lon / CELL)), int(math.floor(lat / CELL))


def split(celldir, pbfs, flush_every=200_000, log=print, add=False):
    import osmium
    os.makedirs(celldir, exist_ok=True)
    buf = collections.defaultdict(list); nbuf = 0; restr = []; seen_ways = set(); stats = collections.Counter()
    def flush():
        nonlocal nbuf
        for c, ws in buf.items():
            with open(os.path.join(celldir, 'c_%d_%d.pkl' % c), 'ab') as fh: pickle.dump(ws, fh, protocol=4)
        buf.clear(); nbuf = 0
    for pbf in pbfs:
        log('reading', pbf)
        fp = osmium.FileProcessor(pbf).with_locations().with_filter(osmium.filter.EntityFilter(osmium.osm.WAY | osmium.osm.RELATION))
        for o in fp:
            if o.is_way():
                t = o.tags; hw = t.get('highway')
                if hw not in CAR or t.get('area') == 'yes': continue
                if o.id in seen_ways: stats['ways in two files'] += 1; continue   # files overlap at borders
                try: c = [(n.ref, n.lon, n.lat) for n in o.nodes]
                except osmium.InvalidLocationError: stats['ways with missing nodes'] += 1; continue
                seen_ways.add(o.id)
                w = (o.id, {k: t.get(k) for k in KEEP if t.get(k) is not None}, [i for i, _, _ in c], [(x, y) for _, x, y in c])
                for cc in {cell_of(x, y) for _, x, y in c}: buf[cc].append(w)
                nbuf += 1; stats['ways'] += 1
                if nbuf >= flush_every: flush()
            elif o.is_relation():
                t = o.tags
                if t.get('type') != 'restriction': continue
                rt = t.get('restriction') or t.get('restriction:motorcar')
                if not rt or t.get('except') and 'motorcar' in t.get('except'): continue
                fr = [m.ref for m in o.members if m.role == 'from' and m.type == 'w']
                to = [m.ref for m in o.members if m.role == 'to' and m.type == 'w']
                via = [(m.type, m.ref) for m in o.members if m.role == 'via']
                if len(fr) == 1 and len(to) == 1 and len(via) == 1 and via[0][0] == 'n':
                    restr.append(dict(type=rt, frm=fr[0], via=via[0][1], to=to[0])); stats['restrictions'] += 1
        flush(); log(pbf, dict(stats))
    rp = os.path.join(celldir, 'restrictions.pkl')
    if add and os.path.exists(rp): restr = pickle.load(open(rp, 'rb')) + restr
    pickle.dump(restr, open(rp, 'wb'), protocol=4)
    return stats


def load_region(celldir, bb):
    """dict(nodes, ways, restrictions) of the car ways with a point in bb = (lon0, lat0, lon1, lat1), or in any
    of a list of such boxes, as osm_extract.py writes it"""
    bbs = [tuple(bb)] if isinstance(bb[0], (int, float)) else [tuple(b) for b in bb]
    cells = collections.defaultdict(list)
    for x0, y0, x1, y1 in bbs:
        cx0, cy0 = cell_of(x0, y0); cx1, cy1 = cell_of(x1, y1)
        for cx in range(cx0, cx1 + 1):
            for cy in range(cy0, cy1 + 1): cells[(cx, cy)].append((x0, y0, x1, y1))
    nodes = {}; ways = []; got = set()
    for (cx, cy), boxes in sorted(cells.items()):
            p = os.path.join(celldir, 'c_%d_%d.pkl' % (cx, cy))
            if not os.path.exists(p): continue
            with open(p, 'rb') as fh:
                while True:
                    try: batch = pickle.load(fh)
                    except EOFError: break
                    for wid, tags, ids, xy in batch:
                        if wid in got or not any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in xy for x0, y0, x1, y1 in boxes): continue
                        got.add(wid)
                        for i, p_ in zip(ids, xy): nodes[i] = p_
                        ways.append(dict(id=wid, tags=tags, nodes=ids))
    restr = [r for r in pickle.load(open(os.path.join(celldir, 'restrictions.pkl'), 'rb')) if r['via'] in nodes]
    return dict(nodes=nodes, ways=ways, restrictions=restr)


if __name__ == '__main__':
    if '--region' in sys.argv:
        k = sys.argv.index('--region'); bb = tuple(map(float, sys.argv[k + 1:k + 5])); out = sys.argv[k + 5]
        o = load_region(sys.argv[1], bb); pickle.dump(o, open(out, 'wb'), protocol=4)
        print('nodes', len(o['nodes']), 'ways', len(o['ways']), 'restrictions', len(o['restrictions']))
    elif sys.argv[2] == '--add':                  # more files into existing cells (they must not overlap them)
        split(sys.argv[1], sys.argv[3:], add=True)
    else:
        celldir = sys.argv[1]
        for f in glob.glob(os.path.join(celldir, 'c_*.pkl')) + glob.glob(os.path.join(celldir, 'restrictions.pkl')): os.remove(f)
        split(celldir, sys.argv[2:])
