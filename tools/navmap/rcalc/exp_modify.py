"""Run the radio's route on modified block data (in memory; nothing on disk changes).
patches: {file: [(abs_offset, bytes)]}"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, json, pickle, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dec'))
import rdb_emu
LOADS = []
def run(case, patches=None, overrides=None, graph=None, setup=None):
    orig = rdb_emu.Tiles.data
    def data(s, f):
        if f not in s.cache:
            b = bytearray(open(os.path.join(rdb_emu.RNW, f), 'rb').read()) if not (overrides and f in overrides) else bytearray(overrides[f])
            for off, by in (patches or {}).get(f, []): b[off:off + len(by)] = by
            s.cache[f] = bytes(b); LOADS.append((f, len((patches or {}).get(f, []))))
        return s.cache[f]
    rdb_emu.Tiles.data = data
    try:
        from rcalc_run import radio_route, block_keys, GRAPH
        g = graph if graph is not None else pickle.load(open(GRAPH, 'rb')); keys = block_keys(overrides)
        rr = radio_route(g, keys, case['a'], case['b'], start_dir=case.get('d0'), links=tuple(tuple(case[k]) if case.get(k) else None for k in ('k0', 'kt')), log=lambda *a: None, setup=setup)
        return rr
    finally:
        rdb_emu.Tiles.data = orig
def elem_links(elems):
    out = []
    for e in elems:
        e = bytes.fromhex(e) if isinstance(e, str) else e
        out.append((struct.unpack_from('<I', e, 4)[0], struct.unpack_from('<H', e, 0)[0]))
    return out
