"""The radio's chain after a route, as far as it is emulated (work in progress towards guidance):

RIF start-up registrations (UpRegs; RIF becomes a client of RI's RouteInfoStatus) -> route process (states 1-9,
via the route interface) -> RouteStatus / ProcessStatus to RIF -> RIF's route-info request (0xd01) -> RI attaches
the route, asks the map database (MDB) for GetRoadPathInfo and the traffic event manager for the route's traffic
messages -> MDB loads the clusters through the emulated RNW data server (card files) and answers; the traffic
answer is "none" -> RI builds its route-info list sets, RouteInfoStatus PARTIAL then COMPLETE, sent to RIF ->
GetRouteInfo (as the guidance interface asks it) answered by RIF.

With --drive the car is placed at the start (pos_emu), the trip starts at the vehicle position, guidance starts
(guide_emu: RGIF, RG, SPEECH) and the car is moved along the route, one position per link; each step prints RG's
distance to the next manoeuvre and the manoeuvre properties that changed.

    python3 guide_chain.py [--drive] [lon,lat lon,lat]   (default: Estació de Tortosa -> Hospital Verge de la Cinta)
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, math, pickle
from rcalc_run import radio_route, GRAPH, block_keys, endpoint, link_copies, spot_location
from mdb_emu import MapDataBase
from pos_emu import Positioning
from guide_emu import Guidance, PROPS

A = (0.52288, 40.80712); B = (0.52420, 40.81115)   # Estació de Tortosa -> Hospital Verge de la Cinta


def resolve_links(g, elems):
    """Route elements (0x74 bytes) -> [(link key, reverse)] on graph g (the card's or a generated one), as
    rcalc_geo.resolve_elems does on the card graph: link number +0, end point in travel direction +0x24; among
    the links ending there, the one starting where the previous ended. Elements with no detail link of g there
    (main-road level, level markers) are skipped."""
    import struct
    K32 = 360 / 2 ** 32
    by_no = {}
    for k in g['links']: by_no.setdefault(k[2], []).append(k)
    pos = g['pos']

    def ends(k):
        l = g['links'][k]; sh = l['shape'] or [pos[l['a']], pos[l['b']]]; return sh[0], sh[-1]

    def dist(p, q):
        return (((p[0] - q[0]) * 111320 * math.cos(math.radians(p[1]))) ** 2 + ((p[1] - q[1]) * 110540) ** 2) ** 0.5
    out = []; prev = None
    for e in elems:
        if struct.unpack_from('<I', e, 4)[0] == 0: prev = None; continue          # level change marker
        lnk, = struct.unpack_from('<H', e); no, rev = lnk & 0x7fff, bool(lnk & 0x8000)
        lon, lat = struct.unpack_from('<ii', e, 0x24); p = (lon * K32, lat * K32)
        best = (1e9, None)
        for k in by_no.get(no, ()):
            a, b = ends(k); d = dist(p, a if rev else b)
            if d > 10: continue
            score = d + (0 if prev is None or dist(prev, b if rev else a) < 10 else 1000)
            if score < best[0]: best = (score, k)
        if best[1] is None: prev = None; continue
        out.append((best[1], rev)); prev = p
    return out


def route_locations(g, keys, r, frac=0.5):
    """Spot locations along route r (radio_route's result), one per detail link of the route, at frac of its
    length in travel direction: [(link id, reverse, location)], for pos_emu's set_position (the car driving the
    route). Main-road (level 1) elements are skipped: positions are on detail links."""
    out = []
    for k, rev in resolve_links(g, r['route']):
        l = g['links'][k]; sh = l['shape'] or [g['pos'][l['a']], g['pos'][l['b']]]; sh = sh[::-1] if rev else sh
        seg = [((x2 - x1) ** 2 + (y2 - y1) ** 2) ** 0.5 for (x1, y1), (x2, y2) in zip(sh, sh[1:])]
        want = frac * sum(seg); where = sh[-1]; p1, p2 = sh[-2], sh[-1]
        for (p1, p2), d in zip(zip(sh, sh[1:]), seg):
            if want <= d and d:
                t = want / d; where = (p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1])); break
            want -= d
        e = endpoint(g, keys, where, k)
        if not e['key']: continue
        loc = spot_location(*link_copies(g, keys, e, [False, True]), where)
        # travel heading, degrees clockwise from north (set_position gives it to DR as the car's direction)
        loc['heading'] = math.degrees(math.atan2((p2[0] - p1[0]) * math.cos(math.radians(p1[1])), p2[1] - p1[1])) % 360
        out.append((k, rev, loc))
    return out


def statuses(ri, sends):
    """The RouteInfoStatus statuses among RI's sends: replies to RIF (application 0x21) with function 0xe, opcode 6."""
    return [m for m, a2, fn, ch in sends if ch == 'reply_0x21' and fn == 0xe
            and ri.emu.read(ri.emu.u32(m + 4) + 0x1a, 1)[0] == 6]


def to_rif(ri, sends, log, what):
    """Deliver RI's RouteInfoStatus statuses in sends to RIF; returns what RIF sent."""
    out = []
    for m in statuses(ri, sends):
        ne = len(ri.errors); out += ri.deliver_route_info_status(m)
        for e in ri.errors[ne:]: log('  RIF', e[0].strip(), e[1][:4])
    if out or statuses(ri, sends): log(f'  RouteInfoStatus to RIF ({what}): {len(statuses(ri, sends))}; RIF sent', [(hex(fn), ch) for m, a2, fn, ch in out])
    return out


def chain(a, b, log=print, position=False, graph=None, keys=None, links=(None, None)):
    """position: the car is placed at a first (pos_emu: posfi SetPositionByLocation, matched NavPosition to RIF)
    and the trip starts at the vehicle position (TripStatus 'tracked'); the Positioning object is ri.pc.
    graph, keys: another map's link graph and block keys (generated blocks: gen/gen_guide_test.py); links: the
    start and destination link keys (radio_route's links; default the nearest links to a and b)."""
    g = graph if graph is not None else pickle.load(open(GRAPH, 'rb')); keys = keys or block_keys(); P = []; early = {}

    def place(pr, ri, loc):   # before CreateTrip: positioning up, RIF registered to its NavPosition, car placed
        early['mdb'] = MapDataBase(ri); k = len(ri.sent)
        pc = ri.pc = Positioning(ri, early['mdb']); pc.route[0x21] = ri.rif
        early['ups'] = ri.rif_start()
        pc.start(ri.sent[k:])
        res, nav = pc.set_position(loc)
        log('position: SetPositionByLocation result opcode', res, '; NavPositions', len(nav))
        if res != 7 or not nav: raise SystemExit('the car could not be placed')

    r = radio_route(g, keys, a, b, links=links, via_rif=True, setup=lambda emu, pr, res: P.append(pr), log=lambda *x: None,
                    position=place if position else None)
    pr = P[0]; ri = pr.ri
    log('route', r['states'], r['summary'], len(r['links']), 'links')
    ups = early['ups'] if position else ri.rif_start()
    log('RIF start-up UpRegs:', len(ups), sorted({hex(fn) for m, a2, fn, ch in ups}))
    first = []
    for m in [m for m, a2, fn, ch in ups if fn == 0xe and ch == 'to_0x34']:
        first += ri.deliver_upreg(m)
    to_rif(ri, first, log, 'first, after UpReg')
    st = ri.deliver_status(r['status'])
    log('status to RIF:', len(st), 'updates; RIF sent', sorted({hex(fn) for m, a2, fn, ch in ri.sent}))
    sends = ri.update_route_info()
    to_rif(ri, sends, log, 'route info request')
    req = [m for m, a2, fn, ch in sends if ch == 'to_0x19' and fn == 0x602]
    log('RI requests:', [(hex(fn), ch) for m, a2, fn, ch in sends])
    if not req: raise SystemExit('RI did not ask the map database')
    mdb = early.get('mdb') or MapDataBase(ri)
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


def drive(a, b, log=print, step_ms=1000, graph=None, keys=None, links=(None, None)):
    """chain(a, b, position=True), guidance started on the trip, the HMI subscribed to RG's manoeuvre properties,
    then the car moved along the route (route_locations; the OS clock moves step_ms per position, firing timers).
    Returns (steps, guidance, route): steps = [(link id, {function: payload of the last status})]."""
    r, ri, mdb = chain(a, b, log=log, position=True, graph=graph, keys=keys, links=links)
    gd = Guidance(ri, {0x19: mdb.mdb}); pc = ri.pc
    gd.start(pc)
    op, pl = gd.start_guidance(max(ri.trips()))
    log('StartGuidance:', {7: 'started', 8: 'error'}.get(op, op), pl.hex())
    if op != 7: raise SystemExit('guidance did not start')
    first = gd.subscribe()
    log('properties:', ', '.join(f'{PROPS.get(f, hex(f))} {"ok" if o == 6 else o}' for f, o, p in first))
    g = graph if graph is not None else pickle.load(open(GRAPH, 'rb')); keys = keys or block_keys(); steps = []
    for k, rev, loc in route_locations(g, keys, r):
        n = len(ri.sent)
        res, nav = pc.set_position(loc)
        pc.pump([x[1] for x in ri.advance(step_ms)])
        st = {f: p for f, o, p in gd.statuses(ri.sent[n:]) if o == 6}
        steps.append((k, st))
        d = st.get(0x121)   # DistanceToNextManeuver: +0 manoeuvre counter, +4 metres (0xffffffff none)
        dist = '' if d is None else f'next manoeuvre {int.from_bytes(d[4:8], "little")} m'
        log(f'  link {k[2]:5d}{" rev" if rev else "    "}: position {"ok" if res == 7 and nav else res}; {dist}',
            sorted(PROPS.get(f, hex(f)) for f in st if f != 0x121))
    return steps, gd, r


if __name__ == '__main__':
    args = [x for x in sys.argv[1:] if x != '--drive']
    a, b = A, B
    if len(args) == 2:
        a, b = (tuple(float(x) for x in v.split(',')) for v in args)
    drive(a, b) if '--drive' in sys.argv else chain(a, b)
