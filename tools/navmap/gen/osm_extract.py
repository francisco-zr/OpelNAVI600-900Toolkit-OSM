"""Extract the road network of a bounding box from an OSM .pbf into a pickle.

python osm_extract.py <pbf> <out.pkl> lon_min lat_min lon_max lat_max
Output: dict(nodes={id: (lon, lat)}, ways=[dict(id, tags, nodes=[ids])], restrictions=[dict(type, from, via, to)])
Only ways usable by cars are kept (plus pedestrian streets, which the card stores as blocked links).
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, pickle, osmium

CAR = {'motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link',
       'tertiary', 'tertiary_link', 'unclassified', 'residential', 'living_street', 'service', 'track', 'road', 'pedestrian'}
KEEP = ('highway', 'name', 'name:es', 'name:ca', 'ref', 'oneway', 'junction', 'maxspeed', 'access', 'motor_vehicle',
        'motorcar', 'vehicle', 'service', 'toll', 'tunnel', 'bridge', 'area', 'lanes')


class H(osmium.SimpleHandler):
    def __init__(s, bb):
        super().__init__(); s.bb = bb; s.ways = []; s.nodes = {}; s.restr = []

    def way(s, w):
        t = w.tags; hw = t.get('highway')
        if hw not in CAR or t.get('area') == 'yes': return
        try: c = [(n.ref, n.lon, n.lat) for n in w.nodes]
        except osmium.InvalidLocationError: return
        x0, y0, x1, y1 = s.bb
        if not any(x0 <= x <= x1 and y0 <= y <= y1 for _, x, y in c): return
        for i, x, y in c: s.nodes[i] = (x, y)
        s.ways.append(dict(id=w.id, tags={k: t.get(k) for k in KEEP if t.get(k) is not None}, nodes=[i for i, _, _ in c]))

    def relation(s, r):
        t = r.tags
        if t.get('type') != 'restriction': return
        rt = t.get('restriction') or t.get('restriction:motorcar')
        if not rt or t.get('except') and 'motorcar' in t.get('except'): return
        fr = [m.ref for m in r.members if m.role == 'from' and m.type == 'w']
        to = [m.ref for m in r.members if m.role == 'to' and m.type == 'w']
        via = [(m.type, m.ref) for m in r.members if m.role == 'via']
        if len(fr) == 1 and len(to) == 1 and len(via) == 1 and via[0][0] == 'n':
            s.restr.append(dict(type=rt, frm=fr[0], via=via[0][1], to=to[0]))


if __name__ == '__main__':
    pbf, out = sys.argv[1], sys.argv[2]; bb = tuple(float(x) for x in sys.argv[3:7])
    h = H(bb); h.apply_file(pbf, locations=True)
    pickle.dump(dict(nodes=h.nodes, ways=h.ways, restrictions=h.restr, bbox=bb), open(out, 'wb'))
    print(len(h.ways), 'ways', len(h.nodes), 'nodes', len(h.restr), 'restrictions')
