"""Dump the radio's per-side, per-level cluster sets when the search starts. python trace4.py <batch> <trip>"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, struct, pickle
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rcalc_run import radio_route, block_keys, GRAPH, M
from unicorn import UC_HOOK_CODE
def sets_of(emu, glue):
    out = {}
    for side, off in (('S', 0xc), ('D', 0x10f0)):
        sd = glue + off; nl = struct.unpack('<H', emu.read(sd + 8, 2))[0]
        for lv in range(nl):
            c = sd + 0x14 + 0x434 * lv + 0x20
            n = struct.unpack('<H', emu.read(c + 0xe, 2))[0]; hdr = emu.read(c + 0x10, 1)[0]
            out[(side, lv)] = [emu.read(c + 4 * hdr + 16 * i, 16) for i in range(n)]
    return out
def run(x):
    g = pickle.load(open(GRAPH, 'rb')); keys = block_keys()
    st = dict(glue=None, sets=None)
    def setup(emu, pr, res):
        def on_glue(uc, a, sz, u): st['glue'] = emu.reg(M.UC_MIPS_REG_A1) & 0xffffffff
        def on_search(uc, a, sz, u):
            if st['sets'] is None and st['glue']: st['sets'] = sets_of(emu, st['glue'])
        emu.uc.hook_add(UC_HOOK_CODE, on_glue, begin=0x312174, end=0x312174)
        emu.uc.hook_add(UC_HOOK_CODE, on_search, begin=0x2f8108, end=0x2f8108)
    rr = radio_route(g, keys, x['a'], x['b'], start_dir=bool(x['path'][0][1]),
                     links=(tuple(x['path'][0][0]), tuple(x['path'][-1][0])), setup=setup)
    return rr, st
if __name__ == '__main__':
    name, trip = sys.argv[1], sys.argv[2]
    x = next(r for r in json.load(open(f'out/{name}.json')) if r['name'].startswith(trip))
    rr, st = run(x)
    inv = {v: k for k, v in block_keys().items()}
    print('glue', hex(st['glue'] or 0))
    for k, L in (st['sets'] or {}).items():
        print(k, len(L))
        for e in L: print('   ', e.hex(), inv.get(e[:8], ''))
    pickle.dump(st, open(f'out/sets_{name}_{trip.replace(" ", "")}.pkl', 'wb'))
