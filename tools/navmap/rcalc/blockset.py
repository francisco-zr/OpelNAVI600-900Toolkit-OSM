"""The radio's own cluster selection: run only states 1 and 5 and read the per-level sets.
blockset(x) -> {level: [(file, page) or key hex, flags hex]}"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, struct, pickle, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rcalc_run import radio_route, block_keys, GRAPH, M
from unicorn import UC_HOOK_CODE
from trace4 import sets_of
_G = _K = _INV = None
def blockset(x):
    global _G, _K, _INV
    if _G is None:
        _G = pickle.load(open(GRAPH, 'rb')); _K = block_keys(); _INV = {v: k for k, v in _K.items()}
    st = {}
    def setup(emu, pr, res):
        def on_glue(uc, a, sz, u): st['glue'] = emu.reg(M.UC_MIPS_REG_A1) & 0xffffffff; st['emu'] = emu
        emu.uc.hook_add(UC_HOOK_CODE, on_glue, begin=0x312174, end=0x312174)
    rr = radio_route(_G, _K, x['a'], x['b'], start_dir=bool(x['path'][0][1]) if x.get('path') else None,
                     links=(tuple(x['path'][0][0]), tuple(x['path'][-1][0])) if x.get('path') else (None, None), setup=setup, stop_after=5)
    sets = sets_of(st['emu'], st['glue'])
    out = {}
    for (side, lv), L in sets.items():
        for e in L:
            if any(e[:8]): out.setdefault(lv, {})[_INV.get(e[:8], e[:8].hex())] = e[8:].hex()
    return {lv: sorted(d.items(), key=str) for lv, d in out.items()}, rr['states']
if __name__ == '__main__':
    name, trip = sys.argv[1], sys.argv[2]
    x = next(r for r in json.load(open(f'out/{name}.json')) if r['name'].startswith(trip))
    t = time.time(); bs, states = blockset(x)
    print('secs', round(time.time() - t, 1), states)
    for lv, L in bs.items(): print(lv, len(L), L)
