"""Extract a car routing graph and some destinations from the local OSM extract."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import osmium, os, json
BB = (0.40, 40.68, 0.70, 40.92)
CAR = {'motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link',
       'tertiary', 'tertiary_link', 'unclassified', 'residential', 'living_street', 'service', 'track', 'road'}
class H(osmium.SimpleHandler):
    def __init__(s): super().__init__(); s.ways = []; s.pois = []
    def way(s, w):
        t = w.tags; hw = t.get('highway')
        if hw in CAR:
            if t.get('access') in ('no', 'private') or t.get('motor_vehicle') in ('no', 'private') or t.get('motorcar') in ('no',): return
            if hw == 'service' and t.get('service') in ('parking_aisle', 'driveway'): return
            try: c = [(n.ref, n.lon, n.lat) for n in w.nodes]
            except osmium.InvalidLocationError: return
            if any(BB[0] <= x <= BB[2] and BB[1] <= y <= BB[3] for _, x, y in c):
                s.ways.append(dict(id=w.id, hw=hw, name=t.get('name'), oneway=t.get('oneway'), junction=t.get('junction'), maxspeed=t.get('maxspeed'), nodes=c))
        if (t.get('railway') == 'station' or t.get('amenity') in ('hospital', 'townhall') or t.get('building') == 'cathedral') and t.get('name'):
            try:
                c = [(n.lon, n.lat) for n in w.nodes]
                s.pois.append(dict(name=t.get('name'), kind=t.get('railway') or t.get('amenity') or t.get('building'), lon=sum(x for x, _ in c) / len(c), lat=sum(y for _, y in c) / len(c)))
            except osmium.InvalidLocationError: pass
    def node(s, n):
        t = n.tags
        if not (BB[0] <= n.location.lon <= BB[2] and BB[1] <= n.location.lat <= BB[3]) if n.location.valid() else True: return
        if (t.get('railway') == 'station' or t.get('amenity') in ('hospital', 'townhall') or t.get('highway') == 'motorway_junction' or t.get('place') in ('town', 'village')) and (t.get('name') or t.get('ref')):
            s.pois.append(dict(name=t.get('name') or ('salida ' + t.get('ref')), kind=t.get('railway') or t.get('amenity') or t.get('highway') or t.get('place'), lon=n.location.lon, lat=n.location.lat))
h = H(); h.apply_file(os.path.join(navpaths.OSM, 'cataluna-latest.osm.pbf'), locations=True)
out = navpaths.ROUTE_OUT + '/'
json.dump(h.ways, open(out + 'osm_ways.json', 'w')); json.dump(h.pois, open(out + 'osm_pois.json', 'w'))
print(len(h.ways), 'ways'); [print(p) for p in h.pois if 0.45 < p['lon'] < 0.70 and 40.72 < p['lat'] < 40.88]
