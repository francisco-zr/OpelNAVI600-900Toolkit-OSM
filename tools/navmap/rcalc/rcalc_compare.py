"""Compare routes calculated by the radio's own route process (emulated) with my card router and OSM."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, pickle, time, traceback
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
ROUTE = navpaths.ROUTE_OUT
sys.path.insert(0, ROUTE)
from rcalc_run import radio_route, block_keys, GRAPH
from routers import Card, Osm, overlap

O = navpaths.ORIGIN   # test origin (navpaths.ORIGIN, public point by default)
DEST = [('Estació de Tortosa', (0.52288, 40.80712)), ('Hospital Verge de la Cinta', (0.52420, 40.81115)),
        ('Ajuntament de Tortosa', (0.52090, 40.81093)), ('Ajuntament de Roquetes', (0.50309, 40.81841)),
        ('Hospital de la Santa Creu (Jesús)', (0.50965, 40.82784)), ('AP-7 salida 319', (0.61158, 40.75765)),
        ("Estació l'Aldea-Amposta", (0.61426, 40.75374)), ('Ajuntament de Camarles', (0.67098, 40.77172))]
PAIRS = [('Estació -> Hospital Verge de la Cinta', DEST[0][1], DEST[1][1])]
for name, p in DEST:
    PAIRS += [(f'calle de pruebas -> {name}', O, p), (f'{name} -> calle de pruebas', p, O)]

if __name__ == '__main__':
    only = sys.argv[1:]
    g = pickle.load(open(GRAPH, 'rb')); keys = block_keys()
    card, osm = Card(), Osm(); card.connect(O); osm.connect(O)
    out_fn = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', os.environ.get('OUT') or ('compare_long.json' if only else 'compare.json'))
    os.makedirs(os.path.dirname(out_fn), exist_ok=True)
    results = []
    for i, (name, a, b) in enumerate(PAIRS):
        if only and str(i) not in only: continue
        t = time.time()
        row = dict(name=name)
        try:
            rc, ro = card.route(a, b), osm.route(a, b)
            # same start and destination links as my router, same driving direction at the start
            rr = radio_route(g, keys, a, b, start_dir=bool(rc['path'][0][1]), links=(rc['path'][0][0], rc['path'][-1][0]))
            mine = [(k[2], bool(dr)) for k, dr in rc['path']]
            radio = [tuple(x) for x in rr['links']]
            same = mine == radio
            # first point where they part
            n = next((j for j, (x, y) in enumerate(zip(mine, radio)) if x != y), min(len(mine), len(radio)))
            # length of the radio route on my graph (same link keys, blocks from my path where they agree)
            row.update(states=rr['states'], same=same, n_mine=len(mine), n_radio=len(radio), split_at=n,
                       radio=radio, mine=mine, elems=[e.hex() for e in rr.get('elems', [])], blocks=sorted({(k[0], k[1]) for k, _ in rc['path']}),
                       card_len=rc['length'], osm_len=ro['length'] if ro else None,
                       ov_osm=min(overlap(rc['geo'], ro['geo']), overlap(ro['geo'], rc['geo'])) if ro else None,
                       text=rr['text'][-400:], secs=time.time() - t)
            print(f'{i:2d} {name:50s} {"IGUAL" if same else "DISTINTA":8s} radio {len(radio):3d} tramos, '
                  f'mío {len(mine):3d}, separa en {n}; tarjeta {rc["length"]:6.0f} m, OSM {row["osm_len"] or 0:6.0f} m '
                  f'({time.time() - t:.0f} s)', flush=True)
        except Exception as ex:
            row.update(error=repr(ex), tb=traceback.format_exc()[-1500:])
            print(f'{i:2d} {name:50s} ERROR {ex!r}', flush=True)
        results.append(row)
        json.dump(results, open(out_fn, 'w'), ensure_ascii=False, indent=1)
