import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rcalc_geo as G
from routers import Card
from l1_expand import expand, expand_dir
c = Card(); c.connect(navpaths.ORIGIN)
canon = lambda k: G.g['alias'].get(k, k)
name = sys.argv[1] if len(sys.argv) > 1 else 'batch_small'
same_n = 0; rows = json.load(open(f'out/{name}.json'))
for x in sorted(rows, key=lambda r: r['name']):
    if 'error' in x: print(x['name'], 'ERROR', x['error']); continue
    E = [bytes.fromhex(h) for h in x['elems']]
    seq, bad = G.resolve_elems(E)
    if len(seq) > 1 and seq[-1][0] == seq[-2][0]: seq = seq[:-1]
    path = c.route(x['a'], x['b'], tuple(x['k0']) if x.get('k0') else None, tuple(x['kt']) if x.get('kt') else None,
                   d0=int(x['path'][0][1]) if x.get('path') else None)['path']   # same start direction as given to the radio
    mine = [(canon(k), d) for k, d in path]; radio = [(canon(k), r) for k, r, lv in seq]
    same = mine == radio; via_l1 = False
    if not same and any(lv == 1 for _, _, lv in seq):
        # level-1 links: expand to their detail members; members must appear in my path in order,
        # with my extra links only inside level-1 stretches
        exp = []
        for k, r, lv in seq:
            if lv == 1: exp += [(canon(kk), None, 1) for kk, dr in expand_dir(k, r)]   # members listed in link direction
            else: exp.append((canon(k), r, 0))
        j = 0; ok = True; gap_ok = True; in_l1 = False
        for k, r, lv in exp:
            q = j
            while q < len(mine) and mine[q][0] != k: q += 1
            if q == len(mine): ok = False; break
            if q > j and not (lv == 1 or in_l1): gap_ok = False
            if lv == 0 and mine[q][1] != r: ok = False
            j = q + 1; in_l1 = lv == 1
        same = via_l1 = ok and gap_ok and j == len(mine)
    same_n += same
    lvl = any(struct.unpack_from('<I', e, 4)[0] == 0 for e in E)
    T = [struct.unpack_from('<I', e, 0x30)[0] for e in E][:len(path)] + [0]
    tot = 0; worst = (0, None)
    if same:
        for j in range(len(path) - 1):
            (k1, d1), (k2, d2) = path[j], path[j + 1]
            node = c.root[c.L[k1]['b'] if d1 == 0 else c.L[k1]['a']]
            t = c.turn(node, k1, d1, k2, d2); st = c.cost(k1) + t; tot += st
            r = T[j] - T[j + 1] if not lvl else 0
            if not lvl and abs(r - st) > abs(worst[0]): worst = (r - st, (j, round(c.cost(k1), 1), t, r))
        tot += c.cost(path[-1][0]) / 2
    extra = ''
    if 'turn' in x and same and len(path) >= 2:
        k1, d1 = path[-2]
        extra = f"; giro bit7 valor {x['turn'][3]} (escala {x['turn'][4]}): radio {T[-3] - T[-2] - c.cost(k1):.1f} s, mi hipótesis {c.turn(c.root[c.L[k1]['b'] if d1 == 0 else c.L[k1]['a']], k1, d1, *path[-1])} s"
    print(f"{x['name']:40s} {'IDÉNTICA' + (' (vía nivel 1)' if via_l1 else '') if same else 'DISTINTA'} {len(radio)}/{len(mine)} tramos"
          + (f"; total radio {T[0]} vs mío {tot:.1f}" + (f"; peor paso {worst[0]:+.1f} s {worst[1]}" if not lvl else '') if same else '') + extra)
    if not same:
        print('    radio', [(k[2], r) for k, r in radio][:12]); print('    mío  ', [(k[2], d) for k, d in mine][:12])
print('idénticas', same_n, 'de', len(rows))
