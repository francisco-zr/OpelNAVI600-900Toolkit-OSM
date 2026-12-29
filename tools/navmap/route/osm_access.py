import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import osmium, os, json
BB = (0.40, 40.68, 0.70, 40.92)
KEYS = ('access', 'motor_vehicle', 'motorcar', 'vehicle', 'emergency', 'psv', 'bus', 'barrier')
class H(osmium.SimpleHandler):
    def __init__(s): super().__init__(); s.w = []
    def way(s, w):
        if not w.tags.get('highway'): return
        try: c = [(n.lon, n.lat) for n in w.nodes]
        except osmium.InvalidLocationError: return
        if any(BB[0] <= x <= BB[2] and BB[1] <= y <= BB[3] for x, y in c):
            s.w.append(dict(hw=w.tags.get('highway'), tags={k: w.tags.get(k) for k in KEYS if w.tags.get(k)}, c=c))
h = H(); h.apply_file(os.path.join(navpaths.OSM, 'cataluna-latest.osm.pbf'), locations=True)
json.dump(h.w, open(os.path.join(navpaths.ROUTE_OUT, 'osm_access.json'), 'w')); print(len(h.w))
