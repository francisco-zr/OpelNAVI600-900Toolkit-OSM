import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, json, os
from routers import Card, Osm, overlap
O = navpaths.ORIGIN   # test origin (navpaths.ORIGIN, public point by default)
DEST = [('Estació de Tortosa', (0.52288, 40.80712)), ('Hospital Verge de la Cinta', (0.52420, 40.81115)),
        ('Ajuntament de Tortosa', (0.52090, 40.81093)), ('Ajuntament de Roquetes', (0.50309, 40.81841)),
        ('Hospital de la Santa Creu (Jesús)', (0.50965, 40.82784)), ('AP-7 salida 319', (0.61158, 40.75765)),
        ("Estació l'Aldea-Amposta", (0.61426, 40.75374)), ('Ajuntament de Camarles', (0.67098, 40.77172))]
card, osm = Card(), Osm(); card.connect(O); osm.connect(O)
out = []
for name, p in DEST:
    for label, a, b in (('ida', O, p), ('vuelta', p, O)):
        rc, ro = card.route(a, b), osm.route(a, b)
        if not rc or not ro: print(name, label, 'NO ROUTE', bool(rc), bool(ro)); continue
        o1, o2 = overlap(rc['geo'], ro['geo']), overlap(ro['geo'], rc['geo'])
        out.append(dict(dest=name, dir=label, card=rc, osm=ro, ov_card=o1, ov_osm=o2))
        print(f"{name:35s} {label:6s} tarjeta {rc['length']/1000:5.2f} km {rc['time']/60:4.1f} min | OSM {ro['length']/1000:5.2f} km {ro['time']/60:4.1f} min | coincidencia {min(o1, o2):.0%}")
json.dump(out, open(os.path.join(navpaths.ROUTE_OUT, 'results.json'), 'w'))
