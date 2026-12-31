"""The radio's chain after a route, as far as it is emulated (work in progress towards guidance):

RIF start-up registrations (UpRegs; RIF becomes a client of RI's RouteInfoStatus) -> route process (states 1-9,
via the route interface) -> RouteStatus / ProcessStatus to RIF -> RIF's route-info request (0xd01) -> RI attaches
the route, asks the map database (MDB) for GetRoadPathInfo and the traffic event manager for the route's traffic
messages -> MDB loads the clusters through the emulated RNW data server (card files) and answers; the traffic
answer is "none" -> RI builds its route-info list sets, RouteInfoStatus PARTIAL then COMPLETE, sent to RIF ->
GetRouteInfo (as the guidance interface asks it) answered by RIF.

    python3 guide_chain.py [lon,lat lon,lat]      (default: Estació de Tortosa -> Hospital Verge de la Cinta)
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, pickle
from rcalc_run import radio_route, GRAPH, block_keys
from mdb_emu import MapDataBase

A = (0.52288, 40.80712); B = (0.52420, 40.81115)   # Estació de Tortosa -> Hospital Verge de la Cinta


def statuses(ri, sends):
    """The RouteInfoStatus statuses among RI's sends: property sends (opcode 6) addressed by a client context."""
    return [m for m, a2, fn, ch in sends if str(ch) == f'self@{ri.ri:#x}' and m in ri.send_ctx
            and (ri.send_args.get(m) or [0])[0] == 6]


def to_rif(ri, sends, log, what):
    """Deliver RI's RouteInfoStatus statuses in sends to RIF; returns what RIF sent."""
    out = []
    for m in statuses(ri, sends):
        ne = len(ri.errors); out += ri.deliver_route_info_status(m)
        for e in ri.errors[ne:]: log('  RIF', e[0].strip(), e[1][:4])
    if out or statuses(ri, sends): log(f'  RouteInfoStatus to RIF ({what}): {len(statuses(ri, sends))}; RIF sent', [(hex(fn), ch) for m, a2, fn, ch in out])
    return out


def chain(a, b, log=print):
    g = pickle.load(open(GRAPH, 'rb')); keys = block_keys(); P = []
    r = radio_route(g, keys, a, b, via_rif=True, setup=lambda emu, pr, res: P.append(pr), log=lambda *x: None)
    pr = P[0]; ri = pr.ri
    log('route', r['states'], r['summary'], len(r['links']), 'links')
    ups = ri.rif_start()
    log('RIF start-up UpRegs:', len(ups), sorted({hex(fn) for m, a2, fn, ch in ups}))
    first = []
    for m in [m for m, a2, fn, ch in ups if fn == 0xe and ch == 17]:
        first += ri.deliver_upreg(m)
    to_rif(ri, first, log, 'first, after UpReg')
    st = ri.deliver_status(r['status'])
    log('status to RIF:', len(st), 'updates; RIF sent', sorted({hex(fn) for m, a2, fn, ch in ri.sent}))
    sends = ri.update_route_info()
    to_rif(ri, sends, log, 'route info request')
    req = [m for m, a2, fn, ch in sends if ch == 'to_0x19' and fn == 0x602]
    log('RI requests:', [(hex(fn), ch) for m, a2, fn, ch in sends])
    if not req: raise SystemExit('RI did not ask the map database')
    mdb = MapDataBase(ri)
    if _os.environ.get('GC_DUMP'):
        m = req[-1]; nb = ri.emu.u32(m + 8); log('request', nb, ri.emu.read(ri.emu.u32(m + 4), nb)[0x20:].hex())
    for rnd in range(50):   # RI asks again for the next part of the route after each answer
        n = len(mdb.clusters)
        msgs = mdb.get_road_path_info(req[-1])
        k = len(ri.sent); ne = len(ri.errors)
        ri.deliver_road_path_info(msgs)
        new = ri.sent[k:]
        log(f'round {rnd}: MDB clusters served', len(mdb.clusters) - n, 'answers', len(msgs), '; RI then sent',
            [(hex(fn), ch) for m, a2, fn, ch in new])
        for e in ri.errors[ne:]:
            if 'invalid RoadInfo category' not in e[1][1:2]: log('  RI', e[0].strip(), e[1][:4])
        to_rif(ri, new, log, f'round {rnd}')
        req = [m for m, a2, fn, ch in new if ch == 'to_0x19' and fn == 0x602]
        if not req: break
    tm = [m for m, a2, fn, ch in sends if ch == 'to_0x14' and fn == 0x142]
    if tm:
        ne = len(ri.errors); k = len(ri.sent); nc = len(ri.fk.calls)
        ri.deliver_no_traffic(tm[-1]); new = ri.sent[k:]
        log('traffic (no messages): RI then sent', [(hex(fn), ch) for m, a2, fn, ch in new])
        for e in ri.errors[ne:]: log('  RI', e[0].strip(), e[1][:4])
        to_rif(ri, new, log, 'after traffic')
    trip = max(ri.trips())
    ne = len(ri.errors); nc = len(ri.fk.calls)
    gri = ri.get_route_info(trip)
    log(f'GetRouteInfo (trip {trip}): RIF sent', [(hex(fn), ch, ri.emu.u32(m + 8)) for m, a2, fn, ch in gri], 'calls', ri.fk.calls[nc:][:6])
    for e in ri.errors[ne:]: log('  RIF', e[0].strip(), e[1][:4])
    return r, ri, mdb


if __name__ == '__main__':
    a, b = A, B
    if len(sys.argv) == 3:
        a, b = (tuple(float(x) for x in v.split(',')) for v in sys.argv[1:3])
    chain(a, b)
