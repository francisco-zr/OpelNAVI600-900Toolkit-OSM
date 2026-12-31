"""Run the radio's route calculation process (rc_rcalc_process, firmware v2.08) in the emulator.

Start and destination are given as entry points (block key + link) on the card's detail network.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, math, pickle, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dec'))
from rdb_emu import RDB, RDB_OBJ, EmuError, M, RNW
from fakes import Fakes
from ann import s_at, raw
from rnwdec2 import all_blocks
from route_list import route_chain
import radio_settings

GRAPH = os.path.join(navpaths.ROUTE_OUT, 'card_graph.pkl')
FILES = ('nav29317.dat', 'nav29367.dat', 'nav29090.dat')


def block_keys(overrides=None):
    """(file, page) -> 8-byte key, taken from the neighbour lists (section 3) of every block.
    overrides: {file: bytes} of generated files, whose blocks may have other sizes and pages (gen/relink.py):
    their keys are taken from those files, and replace the card's keys of the same blocks."""
    from rnwdec2 import header, is_block
    keys = {}
    by_hi = {}
    for f in os.listdir(RNW):
        if f.startswith('nav') and f != 'nav_root.dat':
            with open(os.path.join(RNW, f), 'rb') as fh:
                by_hi[struct.unpack('<I', fh.read(4))[0] >> 16] = f
    srcs = [all_blocks(f) for f in FILES]
    for f, d in sorted((overrides or {}).items()):
        srcs.append((d, [header(d, P) for P in range(0x1000, len(d), 0x1000) if is_block(d, P)]))
    for d, hs in srcs:
        for h in hs:
            if 3 not in h['secs']: continue
            so, sc = h['secs'][3]
            for i in range(sc):
                k = bytes(d[h['P'] + so + 24 * i:h['P'] + so + 24 * i + 8])
                flags, sid = struct.unpack('<II', k)
                if sid >> 16 in by_hi: keys[(by_hi[sid >> 16], flags >> 12 << 12)] = k
    if overrides:
        # a block that moved leaves its old page empty: drop keys that name no block of the generated file
        for (f, P) in list(keys):
            if f in overrides and not is_block(overrides[f], P): del keys[(f, P)]
    return keys


def nearest_link(g, p):
    best = None
    for lid, l in g['links'].items():
        if l['speed'] is None: continue
        for (x1, y1), (x2, y2) in zip(l['shape'], l['shape'][1:]):
            kx = math.cos(math.radians(p[1]))
            dx, dy = (x2 - x1) * kx, y2 - y1
            t = max(0, min(1, (((p[0] - x1) * kx) * dx + (p[1] - y1) * dy) / (dx * dx + dy * dy or 1)))
            dd = math.hypot((x1 + t * (x2 - x1) - p[0]) * kx, y1 + t * (y2 - y1) - p[1])
            if best is None or dd < best[0]: best = (dd, lid)
    return best[0] * 111e3, best[1]


def walk_route(emu, r, depth=0, out=None):
    """Route list: a container (flag 0x20000 at +0x44) holds sub-routes per level at +0xc0 + 0x3c*level;
    a leaf holds u16 count at +0x7a and elements of 0x74 bytes at r + u32(+0x6c)."""
    out = [] if out is None else out
    if depth > 12 or not r: return out
    flags = emu.u32(r + 0x44)
    if flags & 0x20000:
        for lvl in range(10):
            sub = emu.u32(r + 0xc0 + 0x3c * lvl)
            if sub: out.append(('level', depth, lvl, sub)); walk_route(emu, sub, depth + 1, out)
    else:
        n = struct.unpack('<H', emu.read(r + 0x7a, 2))[0]
        base = r + emu.u32(r + 0x6c)
        for i in range(n):
            out.append(('elem', depth, i, bytes(emu.read(base + 0x74 * i, 0x74))))
    return out


class Process:
    PROC_SIZE = 0x67a8

    def __init__(s):
        s.r = RDB(); emu = s.emu = s.r.emu; s.fk = Fakes(emu)
        # the unit constants of the geometry library (.ctors entry 395, 0x7a22b4 -> 0x7a224c: doubles at
        # 0x10645f8-0x1064618 in .bss, e.g. EMU -> metres 2.384185791015625 at 0x1064608, used by 0x7a1fa4); without
        # them RIF's position on the route divides by a zero link length ('OneCellLength is 0')
        if os.environ.get('EMU_UNITS') != '0': emu.call(0x7a22b4)
        emu.stub(0x7e1604, ret=0); emu.stub(0x7e1660, ret=0)   # mutex lock / unlock
        s.out = []
        s.msgs = []
        # status / result messages to other threads: logged, not sent
        # route result files written by state 9 with the trace on: kept in memory
        s.files = {}; s.fds = {}
        def _open(e):
            name = s_at(e.arg(0)) or '?'
            if name == '/dev/trace': return -1   # no trace device: every trace class is off (0x4f5c, 0x500c)
            fd = 100 + len(s.fds); s.fds[fd] = name; s.files[name] = b''; return fd
        def _write(e):
            fd, n = e.arg(0), e.arg(2)
            if fd in s.fds: s.files[s.fds[fd]] += bytes(e.read(e.arg(1), n))
            return n
        emu.stub(0x7fc250, _open); emu.stub(0x7fb9c0, _write); emu.stub(0x7fc2a0, ret=0)
        emu.stub(0x31d5a0, ret=0)   # 'is a message of this type pending?' (interrupts): no
        # The thread's status properties are made by its init method (0x218080, below). EMU_PROPS=0 stubs their
        # senders instead (the emulator before): RouteStatus 0x327a70, ProcessStatus 0x327158 / 0x327528.
        if os.environ.get('EMU_PROPS') == '0':
            for a in (0x327a70, 0x327158, 0x327528):
                emu.stub(a, lambda e, a=a: s.msgs.append(hex(a)) or 0)
        emu.stub(0x29330, s._print_str)
        s.streams = collections.defaultdict(list)
        def _print_int(e):
            v = str(e.arg(1) & 0xffffffff); s.out.append(v); s.streams[e.arg(0)].append(v); return e.arg(0)
        emu.stub(0x1418, _print_int)   # stream << integer
        s.proc = emu.alloc(0x6800)
        if os.environ.get('WATCH'):
            from unicorn import UC_HOOK_MEM_WRITE
            lo = s.proc + int(os.environ['WATCH'], 16)
            def _w(uc, acc, addr, size, value, user):
                print(f'  write {addr - s.proc:#x} = {value & 0xffffffff:#x} at pc {emu.reg(M.UC_MIPS_REG_PC):#x} bt {emu.backtrace(4)}')
            emu.uc.hook_add(UC_HOOK_MEM_WRITE, _w, begin=lo, end=lo + 7)
        # (process, application, application id, component: +0x1d0, whose slot 35 gives the FI version the
        # process decodes RIF's jobs with, database)
        emu.call(0x217ae8, s.proc, s.fk.component('app'), 0x1e, s.fk.component('arg3'), RDB_OBJ)
        # the member allocations of the thread's init method 0x2193e4 (without its OS parts)
        st = s.proc + 0x1d8
        for fn, off in ((0x20dd14, 0x6794), (0x31d874, 0x1c70), (0x30a9b8, 0x4474), (0x2edb68, 0x668c), (0x2a0588, 0x6728)):
            emu.call(fn, s.proc + off, st)
            if emu.u32(st): raise EmuError(f'init {fn:#x}: status {emu.u32(st):#x}')
        # The init method starts by loading the route calculation settings from the registry (0x2193f8 ->
        # 0x218a18: the config objects at +0x42c0 and +0x43d4, read through 0x215358 -> 0x3e00): U-turn
        # resistances, glue-area punishments, route resolution per level, ROSA options... Without it the
        # constructors' defaults stay, which differ in about 60 values (U-turn resistance 100/120/90 instead of
        # 180, for one). 0x3e00 is the OS registry read: answered from the radio's registries.uli.
        # EMU_REGISTRY=0 keeps the constructors' defaults (the emulator before this step).
        # Status properties (0x218080): RouteStatus (FI function 0x903, built by 0x326ec0) at +0x679c and
        # ProcessStatus (0x902, 0x32702c) at +0x67a0. States 1-11 update them through 0x217190 -> 0x327a70
        # (RouteStatus: route handle, status code, decision points for guidance, ...) and 0x327158 / 0x327528.
        # An update copies the new value to property +0x3c and calls 0x7dd020, the framework's notification of
        # the registered clients (other threads): kept here in s.status (property, value bytes). Other properties
        # (RI's RouteInfoStatus, ...) go through the framework's code.
        s.status = []
        if os.environ.get('EMU_PROPS') != '0':
            # register the property with the framework: the route process has no property server; other threads'
            # servers (rtf property server, vtable 0xc77e18: RIF, RI, guidance) take theirs
            emu.stub(0x7dbe60, lambda e: 'jumped' if e.arg(0) and emu.u32(e.arg(0)) == 0xc77e18 else 0)
            def _notify(e):   # (kind, value bytes, data of the RouteStatus vector at value +0x54)
                p = e.arg(0)
                kind = {emu.u32(s.proc + 0x679c): 'RouteStatus', emu.u32(s.proc + 0x67a0): 'ProcessStatus'}.get(p)
                if kind is None: return 'jumped'   # other threads' properties (RouteInfo): the framework's own code
                vec = b''
                if kind == 'RouteStatus':
                    b, n = emu.u32(p + 0x3c + 0x54), emu.u32(p + 0x3c + 0x58) - emu.u32(p + 0x3c + 0x54)
                    if b and 0 < n < 0x10000: vec = bytes(emu.read(b, n))
                s.status.append((kind, bytes(emu.read(p + 0x3c, 0x90)), vec)); s.msgs.append(kind); return 0
            emu.stub(0x7dd020, _notify)
            emu.call(0x218080, s.proc)
        reg = radio_settings.registry()
        if reg is not None:
            s.reg_missing = []
            def _regread(e):
                sec, key = s_at(e.arg(1)) or '', s_at(e.arg(2)) or ''
                v = radio_settings.value(reg, sec, key)
                if v is None: s.reg_missing.append((sec, key)); return 0
                emu.write(e.arg(3), struct.pack('<I', v)); return 1
            emu.stub(0x3e00, _regread); emu.stub(0x216570, ret=0)   # registry read; 'value missing' log
            emu.call(0x218a18, s.proc)

    def _print_str(s, emu):
        t = s_at(emu.arg(1))
        s.out.append(t if t is not None else f'<{emu.arg(1):#x}>')
        s.streams[emu.arg(0)].append(t if t is not None else '')
        return emu.arg(0)

    def set_locdesc(s, off, clusters, entries, where):
        """clusters: [(key8, level)]; entries: [(cluster index, link ref)]; where: (lon, lat) degrees."""
        emu = s.emu; d = s.proc + off
        K = 2 ** 32 / 360
        sm = emu.alloc(12, struct.pack('<iiHH', round(where[0] * K), round(where[1] * K), 0, 0))
        emu.write(d + 0x6c, struct.pack('<IIII', sm, 12, 1, 1)); emu.write(d + 0x6c + 0x14, b'\x01')
        cm = emu.alloc(16 * len(clusters))
        for i, (k, lvl) in enumerate(clusters):
            n_in = sum(1 for ci, _ in entries if ci == i)
            emu.write(cm + 16 * i, k + bytes([lvl, 0, 0, 0]) + struct.pack('<I', n_in))   # +0xc: OneCells
        em = emu.alloc(28 * len(entries))
        for i, (ci, lref) in enumerate(entries):
            # +8 Resistance, +0xc ROSA, +0x10 GBWZ, +0x11 RelLength (% along the link)
            emu.write(em + 28 * i, struct.pack('<iiIIBBHHHH', -1, -1, 0, 0, 0, 50, 0, 0, ci, lref))
        for a, mem, n, size in ((d + 0x84, cm, len(clusters), 16), (d + 0x9c, em, len(entries), 28)):
            emu.write(a, struct.pack('<IIII', mem, size * n, 1, n))
            emu.write(a + 0x14, b'\x01')


STEPS = {1: 0x325f84, 2: 0x320f70, 3: 0x321da8, 4: 0x32208c, 5: 0x320584, 6: 0x32064c, 7: 0x322ef4,
         8: 0x32170c, 9: 0x324be4, 10: 0x3229bc, 11: 0x321984, 12: 0x3209dc}


def endpoint(g, keys, p, lid=None):
    dd, lid = (0.0, lid) if lid else nearest_link(g, p)
    f, P, k = lid
    return dict(lid=lid, dist=dd, key=keys.get((f, P)), link=k)


def link_copies(g, keys, e, dirs, all_copies=True):
    """Clusters and entries of endpoint e (endpoint()) for the directions dirs (True = against the link): a link on a
    block border exists in both blocks; like map matching, give every copy (each in its own cluster, direction bit
    adjusted to the copy's orientation). Returns ([(block key, 0)], [(cluster index, link | 0x8000 if against)])."""
    al = g.get('alias', {}); L = g['links']; lid = e['lid']; can = al.get(lid, lid)
    cl, en = [(e['key'], 0)], [(0, e['link'] | (0x8000 if d else 0)) for d in dirs]
    if not all_copies: return cl, en
    ref = L.get(lid)
    for cp in [a for a, b in al.items() if b == can] + [can]:
        if cp == lid or cp not in L or not ref or keys.get((cp[0], cp[1])) is None: continue
        pa, ra, rb = g['pos'][L[cp]['a']], g['pos'][ref['a']], g['pos'][ref['b']]
        same = (pa[0] - ra[0]) ** 2 + (pa[1] - ra[1]) ** 2 <= (pa[0] - rb[0]) ** 2 + (pa[1] - rb[1]) ** 2
        ci = len(cl); cl.append((keys[(cp[0], cp[1])], 0))
        en += [(ci, cp[2] | (0x8000 if (d if same else not d) else 0)) for d in dirs]
    return cl, en


def spot_location(cl, en, where):
    """Clusters and entries (link_copies) -> the spot location ri_emu builds (RouteInfo._spot)."""
    dirs = {}
    for ci, l in en: dirs.setdefault((ci, l & 0x7fff), set()).add(bool(l & 0x8000))
    if any(d == {False} for d in dirs.values()):
        raise ValueError('a spot destination cannot give only the link direction (start_dir)')
    return dict(where=where, clusters=[k for k, _ in cl],
                cells=[(ci, l, 1 if d == {False, True} else 2) for (ci, l), d in dirs.items()])


def radio_route(g, keys, A, B, fast=100, short=0, green=0, start_dir=None, links=(None, None), log=print, setup=None, stop_after=None, all_copies=True, via_rif=False, position=None):
    """Run states 1 -> 5 -> 8 -> 9 of the radio's route process for A -> B (lon, lat).
    Returns dict(links=[(link index, reverse)], route=elements of the chosen route in order (0x74 bytes each),
    elems=the whole element list as stored, summary, text, states).
    via_rif: build the job through the radio's route interface (ri_emu) instead of writing it by hand.
    position (with via_rif): position(pr, ri, spot at A) gives RIF a vehicle position there before CreateTrip (pos_emu),
    and the trip starts at the vehicle position, as when the driver navigates from where the car is (TripStatus
    'tracked')."""
    ea, eb = endpoint(g, keys, A, links[0]), endpoint(g, keys, B, links[1])
    if not ea['key'] or not eb['key']:
        raise ValueError(f'no block key for {ea["lid"] if not ea["key"] else eb["lid"]}')
    pr = Process(); emu = pr.emu
    # both directions of the start and destination links (bit 15 = against the link direction)
    # the start is the car's position: its first entry point acts as the driving direction
    cs, es = link_copies(g, keys, ea, [False, True] if start_dir is None else [bool(start_dir)], all_copies)
    cd, ed = link_copies(g, keys, eb, [False, True], all_copies)
    if via_rif:
        # the radio's own request chain (ri_emu): CreateTrip with spot destinations -> StartRouteCalculation ->
        # the master's route job -> the route process's ActivateRouteCalculation fills ids, locations, options
        from ri_emu import RouteInfo, dataset_id
        ri = pr.ri = RouteInfo(pr); ri.announce_dataset(dataset_id() or 1)   # pr.ri: for setup / later steps
        start = spot_location(cs, es, A)
        if position is not None: position(pr, ri, start); start = None
        ri.activate(ri.start_route(ri.create_trip(start, spot_location(cd, ed, B), dict(fast=fast, short=short, green=green))))
    else:
        pr.set_locdesc(0x1d14, cs, es, A)
        pr.set_locdesc(0x1e04, cd, ed, B)
        emu.write(pr.proc + 0x1c70, struct.pack('<HHHHI', 1, 1, 0, 0, 1))   # route, trip, segment, -, database id
        emu.write(pr.proc + 0x2070, struct.pack('<I', 1))   # database handle (0x17ca34 in the job intake)
        # database id in the objects that open cache handles (normally copied from the job in state 0)
        for off in (0x668c + 0x10, 0x4474 + 0x38):
            emu.write(pr.proc + off, struct.pack('<I', 1))
    # per-country speed profile of the route options (normally sent by the HMI with the job):
    # entries of u16 country + 8 road classes x 2 speeds (u16); four variants at +0/+4/+8/+0xc,
    # cached index at +0x54, count at +0x56 (lookup 0x20f584). The search looks it up for the country of
    # every link (0x20f4e4: block +0x50, or the link's record 0x1d in a block of several countries); a
    # country without an entry, or with speed 0, stops state 9 with 0x22800001 (0x20fe18). So every country
    # of the database gets an entry: its default speeds, +4 of its 0x84-byte entry in the country table
    # (nav_root.dat records 0x16/0x39; for Spain the same 16 bytes state 1 loads at proc+0x6740). With
    # Spain alone, every trip in Andorra stopped in state 9.
    cv = pr.r.conv; tb, nc = struct.unpack('<IH', cv.emu.read(cv.ctab, 6))
    cents = [cv.emu.read(tb + 0x84 * q, 0x84) for q in range(nc)]
    cents.sort(key=lambda e: struct.unpack_from('<H', e)[0] != 0x1670)       # Spain first, as before
    cfg = pr.proc + 0x2010
    if not via_rif:   # the radio's job brings one entry per country of the database, without speeds
        ent = emu.alloc(34 * nc, b''.join(e[:2] + bytes(32) for e in cents))
        emu.write(cfg, struct.pack('<IIII', ent, ent, ent, ent)); emu.write(cfg + 0x54, struct.pack('<HH', 0, nc))
        emu.write(pr.proc + 0x1f10 + 0x3d, bytes([fast, short, green]))   # route type shares (%)
    speeds = {struct.unpack_from('<H', e)[0]: struct.pack('<16H', *e[4:0x14]) for e in cents}
    emu.write(emu.u32(pr.proc + 0x1218) + 0x30, b'\x01')   # trace on: state 9 prints the route summary
    from unicorn import UC_HOOK_CODE
    res = dict(summary={}, states=[], ends=(ea, eb))
    def _sum(name):
        def f(uc, addr, size, user): res['summary'][name] = emu.reg(M.UC_MIPS_REG_V0) & 0xffffffff
        return f
    emu.uc.hook_add(UC_HOOK_CODE, _sum('elem_length'), begin=0x325384, end=0x325384)   # after 0x1ab5e0
    emu.uc.hook_add(UC_HOOK_CODE, _sum('resistance'), begin=0x3252d8, end=0x3252d8)    # after 0x1ab560
    def _route(uc, addr, size, user):
        res['elems'] = [e[3] for e in walk_route(emu, emu.reg(M.UC_MIPS_REG_S2) & 0xffffffff) if e[0] == 'elem']
    emu.uc.hook_add(UC_HOOK_CODE, _route, begin=0x325198, end=0x325198)
    if setup: setup(emu, pr, res)   # extra hooks (tracing)
    state = 1
    for it in range(int(os.environ.get('EMU_FOLLOW_STEPS', 8)) if os.environ.get('EMU_FOLLOW') else 8):
        emu.write(pr.proc + 0x1ce8, struct.pack('<I', state))
        emu.call(STEPS[state], pr.proc, max_insns=2_000_000_000)
        nxt = emu.u32(pr.proc + 0x1ce8); err = emu.u32(pr.proc + 0x1d8)
        res['states'].append((state, nxt, err))
        if state == 1:   # the country table at proc+0x6740 is now loaded: default speeds by country code
            n = struct.unpack('<H', emu.read(cfg + 0x56, 2))[0]
            for v in range(4):
                for q in range(n):
                    a = emu.u32(cfg + 4 * v) + 34 * q; c = struct.unpack('<H', emu.read(a, 2))[0]
                    if c in speeds: emu.write(a + 2, speeds[c])
        # state 9 ends the run; EMU_FOLLOW=1 (diagnosis) follows the states the radio asks for after it
        if os.environ.get('EMU_FOLLOW'):
            print(f'  state {state} -> {nxt} status {err:#x} msgs {pr.msgs[-3:]}', flush=True)
            if nxt == 0: break
        elif nxt in (0, 11, 12) or nxt == state or state == 9: break
        if stop_after is not None and state == stop_after: break
        state = nxt
    res['loaded'] = len(pr.r.loaded)
    res['status'] = pr.status   # status property updates (RouteStatus / ProcessStatus value bytes)
    res['text'] = ''.join(x for x in pr.out if not x.startswith('<'))
    res['route'] = elems = route_chain(res.get('elems', []), res['summary'])   # 'elems' keeps the whole list
    links = [(struct.unpack_from('<H', e)[0] & 0x7fff, bool(struct.unpack_from('<H', e)[0] & 0x8000)) for e in elems]
    if len(links) > 1 and links[-1][0] == links[-2][0]:
        links = links[:-1]   # last element: the destination point on the final link
    res['links'] = links
    return res


if __name__ == '__main__':
    import time
    g = pickle.load(open(GRAPH, 'rb'))
    keys = block_keys()
    A = (0.52288, 40.80712); B = (0.52420, 40.81115)   # Estació de Tortosa -> Hospital Verge de la Cinta
    t = time.time()
    r = radio_route(g, keys, A, B)
    print('states', r['states'], 'clusters', r['loaded'], f'{time.time() - t:.0f} s')
    print('links', r['links'])
    for e in r['elems']: print('  ', e[:0x30].hex())
