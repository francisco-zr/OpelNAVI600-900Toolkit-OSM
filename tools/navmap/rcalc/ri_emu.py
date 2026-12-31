"""After the route: the radio's route interface thread (RIF, with the route-calculation master logic and the trip
handle database) and the route-info worker (RI), run in the same emulator as the route process (rcalc_run).

The route process computes the route in states 1-9 and announces it with its RouteStatus property
(procnav_emu_README.md, "After the route"). In the radio, RIF reads that status, stores the route list in the trip
handle database (THDB) and the RI worker builds the route info (crossroads, names, signposts, instructions) that
guidance uses. Here both threads are made like the radio's application does (0x178954: constructors 0x1a7c50 and
0x193d84, init methods 0x1a8d4c and 0x1a0ad4) with the operating-system parts replaced:

- base thread init 0x173554 (message queue, channels): fake input channel, own channel and channel factory;
- channels to the other components (0x26df84): fake objects that log their calls (`fk.calls`);
- thread priority by name (0x387c): `<NAME>_PRIO` from the registry's APP_THREAD keys;
- registry dwords (0x3e00) are already answered by rcalc_run.Process;
- error/trace prints (0x7f7500 ...) are kept in `errors`.

The stubs are global to the emulator. A route computed with them attached (radio_route(..., via_rif=True)) gave
the same result as without, but the 39-trip validation runs without them.

The radio's own route request chain can also be driven (procnav_emu_README.md, "The route interface thread"):
announce_dataset (RDBAccessibility) -> create_trip (CreateTrip with spot destinations) -> start_route
(StartRouteCalculation: the master builds the route job, FI function 0x904) -> activate (the route process's
s32OnActivateRouteCalculation fills the job that rcalc_run otherwise writes by hand).
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import os, re, struct
from rdb_emu import RDB_OBJ, EmuError, M
from ann import s_at
import radio_settings

RIF_SIZE, RI_SIZE = 0xa78, 0x760
GLOBAL_FB7530 = 0xfb7530   # passed to both constructors by the application (as for the route workers)
THDB = GLOBAL_FB7530       # trip handle database, shared by RIF and RI; DataSetId at +0x83d8
K_WGS = 2 ** 32 / 360      # degrees -> s32 WGS84 units
# route criteria of fi_tcl_CurrentRouteOption (+8 type, +0xc weight %, the weights add up to 100): the RIF check
# 0x285654 maps type 1 / 2 / 0x24 to the fast / short / economic shares (route process proc+0x1f4d..0x1f4f)
CRITERIA = {'fast': 1, 'short': 2, 'green': 0x24}


def dataset_id(card=None):
    """The card's DataSetId (cryptnav/data/dataset.cfg, DATASET_ID); the map database announces it."""
    p = os.path.join(navpaths.DATA, 'unpacked', card or navpaths.CARD, 'cryptnav/data/dataset.cfg')
    if not os.path.exists(p): return None
    m = re.search(r"DATASET_ID\{\s*'(\d+)'", open(p, errors='replace').read())
    return int(m.group(1)) if m else None


class RouteInfo:
    def __init__(s, pr):
        s.pr = pr; emu = s.emu = pr.emu; fk = s.fk = pr.fk
        s.errors = []
        reg = radio_settings.registry() or {}

        def _prio(e):   # OS: thread priority by thread name
            name = (s_at(e.arg(1)) or '').upper()
            v = next((v for (sec, k), v in reg.items() if k == name + '_PRIO' and sec.endswith('APP_THREAD')), None)
            if v is None: return 0xffffffff
            emu.write(e.arg(2), struct.pack('<I', v)); return 0
        emu.stub(0x387c, _prio)
        emu.stub(0x17a0e8, ret=0)   # make the directories of a log file

        # messages the threads send: (copy of the message object, a2, function, channel: RIF channel number,
        # 'self@<thread>' or 'to_<thread id>')
        s.sent = []
        s.send_args = {}   # message copy -> send arguments 4-7 (stack)
        s.send_ctx = {}    # message copy -> context bytes, for sends addressed by a message context

        def _send(e, k=1):   # channel slot 4: send(message, opcode, function); the message is on the sender's stack
            o = e.arg(1); n = emu.u32(o + 8); c = emu.alloc(0x40, emu.read(o, 0x28))
            try:
                d = emu.alloc(n + 8, emu.read(emu.u32(o + 4), n)); emu.write(c + 4, struct.pack('<I', d))
                # kind 1: the handle at +0x10 is the data pointer too (receivers read the header through it)
                if emu.u32(o + 0xc) == 1 and emu.u32(o + 0x10) == emu.u32(o + 4): emu.write(c + 0x10, struct.pack('<I', d))
            except Exception: pass
            s.sent.append((c, e.arg(2), e.arg(3), k)); s.send_args[c] = [e.arg(i) for i in range(4, 8)]
            if e.arg(3) >= 0x10000:   # send(message, x, context, opcode): the reply's addressee (rc_tclMsgContext)
                s.send_ctx[c] = emu.read(e.arg(3), 0x18)
            return 0
        s._send = _send

        def _base_init(e):
            o = e.arg(0)
            emu.write(o + 0x1c0, struct.pack('<I', fk.obj('chan_in')))
            if not emu.u32(o + 0x34):   # the thread's own queue
                emu.write(o + 0x34, struct.pack('<I', fk.obj('chan_self', impl={4: lambda e, o=o: _send(e, f'self@{o:#x}')})))
            if not emu.u32(o + 0x1d4):   # channel factory: slot 6 opens a channel to the thread id in a2
                emu.write(o + 0x1d4, struct.pack('<I', fk.obj('chan_factory', impl={6: lambda e: fk.obj('chan_to_%#x' % (e.arg(2) & 0xffff), impl={4: lambda e2, t=e.arg(2) & 0xffff: _send(e2, f'to_{t:#x}')})})))
            return 0
        emu.stub(0x173554, _base_init)

        def _chans(e):   # RIF channels to the other components
            o = e.arg(0)
            for k in range(18):
                emu.write(o + 4 + 4 * k, struct.pack('<I', fk.obj(f'rif_chan{k + 1}', impl={4: lambda e, k=k: _send(e, k + 1)})))
            return 0
        emu.stub(0x26df84, _chans)

        def _shm(e):   # OS shared memory for messages: kind 2 (message pool) -> kind 1 (heap), then the original code
            if e.arg(2) == 2: emu.uc.reg_write(M.UC_MIPS_REG_A2, 1)
            return 'jumped'
        emu.stub(0x7c8f28, _shm)

        # error/trace prints are logged only while RIF/RI code runs (s.capture). Elsewhere they behave as without
        # RouteInfo: the trace functions return 0 (procnav_emu's default stubs), 0x2164b8 runs. Logging every call
        # of the route states made a route take ten times longer.
        s.capture = True

        def _err(e):
            if not s.capture: return 0
            args = [e.arg(4 + i) for i in range(4)]
            s.errors.append((s_at(e.arg(3)) or '?', [s_at(a) or hex(a) for a in args], hex(e.reg(M.UC_MIPS_REG_RA)))); return 0
        for a in (0x7f7500, 0x7f7548, 0x7f75d8, 0x7f7620, 0x7f76f8):
            emu.stub(a, _err)

        def _warn(e):
            if not s.capture: return 'jumped'
            s.errors.append(('warning', hex(e.reg(M.UC_MIPS_REG_RA)))); return 0
        emu.stub(0x2164b8, _warn)

        # the application's thread registry: route workers at +0x30 (count +0x5c), the TMC worker at +0x58
        s.app = fk.obj('app_threads')
        emu.write(s.app + 0x30, struct.pack('<I', pr.proc)); emu.write(s.app + 0x5c, struct.pack('<I', 1))
        emu.write(s.app + 0x58, struct.pack('<I', fk.obj('tmc_worker', size=0x6e40)))

        s.rif = emu.alloc(RIF_SIZE)
        emu.call(0x1a7c50, s.rif, s.app, fk.component('rif_arg'), RDB_OBJ, GLOBAL_FB7530)
        r = emu.call(0x1a8d4c, s.rif, max_insns=200_000_000)
        if r & 0xffffffff: raise EmuError(f'RIF init: {r:#x} {s.errors[-3:]}')

        s.ri = emu.alloc(RI_SIZE)
        emu.call(0x193d84, s.ri, s.app, 0x34, fk.component('ri_arg'), RDB_OBJ, GLOBAL_FB7530)
        if not emu.u32(s.ri + 8): emu.write(s.ri + 8, struct.pack('<I', emu.alloc(16, b'RI_WORKER\0')))   # thread name
        r = emu.call(0x1a0ad4, s.ri, max_insns=200_000_000)
        if r & 0xffffffff: raise EmuError(f'RI init: {r:#x} {s.errors[-3:]}')

    # ---- the route request chain ------------------------------------------------------------------------------
    def fi_msg(s, obj, ver=0):
        """Serialize an FI object into a new message (0x875fd4)."""
        m = s.emu.alloc(0x40); s.emu.call(0x875fd4, m, obj, ver); return m

    def announce_dataset(s, dsid):
        """rcfi_tclMsgRDBAccessibilityStatus (+0xc DataSetId) to RIF (0x277d98) and RI (0x2317f4): the THDB keeps the
        id (+0x83d8); CreateTrip refuses locations of another data set and, without one, has 'no DataBase'."""
        emu = s.emu
        for fn, obj in ((0x277d98, emu.u32(s.rif + 0x84c)), (0x2317f4, s.ri)):
            o = emu.alloc(0x40); emu.call(0x191114, o); emu.write(o + 0xc, struct.pack('<I', dsid))
            emu.call(fn, obj, s.fi_msg(o), max_insns=100_000_000)
        if emu.u32(THDB + 0x83d8) != dsid: raise EmuError('RDBAccessibility: DataSetId not taken')
        s.dsid = dsid

    def _vec(s, v, i, size):   # element i of an FI vector object at v (begin pointer at v + 4)
        return s.emu.u32(v + 4) + size * i

    def _spot(s, loc):
        """fi_tcl_NavLocationBinContainer (type 2) -> NavLocationDesc type 1 -> NavLocationDataDesc, spot destination.
        loc: dict(where=(lon, lat), clusters=[key8], cells=[(cluster index, link ref, direction)]);
        direction (e8_NavOneCellDirection, read in 0x32bf20): 1 both, 2 against the link only, 3 both, 0 none."""
        emu = s.emu; P = struct.pack; lon, lat = (round(x * K_WGS) for x in loc['where'])
        spot = emu.alloc(0x24); emu.call(0x2b98a0, spot)
        emu.call(0x29e41c, spot + 4, len(loc['clusters'])); emu.call(0x99463c, spot + 0x14, len(loc['cells']))
        for i, k in enumerate(loc['clusters']):   # fi_tcl_NavClusterDesc: level, block key in three parts
            c = s._vec(spot + 4, i, 16)
            emu.write(c + 4, bytes([0])); emu.write(c + 6, k[6:8]); emu.write(c + 8, k[0:4]); emu.write(c + 0xc, k[4:6])
        for i, (ci, link, d) in enumerate(loc['cells']):   # fi_tcl_NavSpotDestinationOneCellDesc (100 bytes)
            o = s._vec(spot + 0x14, i, 100)
            emu.write(o + 8, P('<H', link)); emu.write(o + 0x10, P('<I', d)); emu.write(o + 0x18, P('<H', ci))
            emu.write(o + 0x2c, P('<i', 50)); emu.write(o + 0x34, P('<i', 100))   # offset / length (EMU): 50 %
            emu.write(o + 0x48, P('<i', lon)); emu.write(o + 0x50, P('<i', lat))
        dd = emu.alloc(0x40); emu.call(0x2ba59c, dd)
        emu.write(dd + 8, P('<I', s.dsid)); emu.write(dd + 0x10, P('<I', 1))   # DataSetId, indexed destination type
        emu.call(0x59d170, dd + 0x14, 1); w = s._vec(dd + 0x14, 0, 20)          # object point (required)
        emu.write(w + 8, P('<i', lon)); emu.write(w + 0x10, P('<i', lat))
        emu.write(dd + 0x38, P('<I', 3)); emu.write(dd + 0x3c, P('<I', spot))   # nav data type 3: spot
        ver = struct.unpack('<HH', emu.read(0xcba95c, 4))[1]   # newest container version the RIF reads (0x962380)
        cont = emu.alloc(0x80); emu.call(0x165534, cont)
        emu.write(cont + 0x10, bytes([ver])); emu.write(cont + 0x18, P('<I', 2))
        emu.write(cont + 0x24, P('<I', 1)); emu.write(cont + 0x28, P('<I', dd))
        for _ in range(2):   # +4: size of what follows it
            n = emu.call(emu.u32(emu.u32(cont) + 8), cont, ver); buf = emu.alloc(n + 16); w = emu.alloc(0x40)
            emu.call(0x142c0c, w, buf, buf + n, ver); emu.call(0x875b10, w, cont)
            raw = emu.read(buf, n); emu.write(cont + 4, P('<I', n - 4))
        return raw[4:]

    def _bin_criterion(s, crit, blob):   # fi_tcl_LocationDescriptor: data type 0x15, fi_tcl_BinContainer
        emu = s.emu
        bc = emu.alloc(0x20); emu.call(0x1269a0, bc)
        m = emu.alloc(len(blob), blob); emu.write(bc + 8, struct.pack('<III', m, m + len(blob), m + len(blob)))
        emu.write(crit + 0x10, struct.pack('<I', 0x15)); emu.write(crit + 0x14, struct.pack('<I', bc))

    def trips(s):
        """{trip number: trip object} of the THDB trip table."""
        out = {}
        for k in range(1, 11):
            t = s.emu.call(0x237cb0, THDB + 0xa8, 0, k)
            if t: out[struct.unpack('<H', s.emu.read(t, 2))[0]] = t
        return out

    def create_trip(s, start, dest, shares=None):
        """CreateTrip (FI function 5) with one trip segment and one route definition; returns the trip number."""
        emu = s.emu; shares = {k: v for k, v in (shares or {'fast': 100}).items() if v}
        fi = emu.alloc(0x80); emu.call(0x27ae88, fi)
        emu.call(0x977d70, fi + 0x10, 1)                                    # start location: one criterion
        emu.call(0x8dac0c, fi + 0x54, 1); seg = s._vec(fi + 0x54, 0, 0x14)  # trip segment: one destination
        emu.call(0x99f2f8, seg + 4, 1); loc = s._vec(seg + 4, 0, 0x14); emu.call(0x977d70, loc + 4, 1)
        emu.call(0x8d6944, fi + 0x64, 1); rd = s._vec(fi + 0x64, 0, 0x14)   # route definition: options per segment
        emu.call(0x99aa9c, rd + 4, 1); rsd = s._vec(rd + 4, 0, 0x38)
        emu.call(0x8ce434, rsd + 0x28, len(shares))
        for i, (k, v) in enumerate(shares.items()):
            cr = emu.call(0x26fedc, rsd + 0x28, i)
            emu.write(cr + 8, struct.pack('<I', CRITERIA[k])); emu.write(cr + 0xc, bytes([v]))
        s._bin_criterion(s._vec(fi + 0x10, 0, 24), s._spot(start))
        s._bin_criterion(s._vec(loc + 4, 0, 24), s._spot(dest))
        before = set(s.trips()); ne = len(s.errors)
        emu.call(0x27f2ec, s.rif, s.fi_msg(fi), max_insns=300_000_000)
        new = set(s.trips()) - before
        if len(new) != 1: raise EmuError(f'CreateTrip failed: {s.errors[ne:][-3:]}')
        return new.pop()

    def start_route(s, trip):
        """StartRouteCalculation (FI function 0xa): the master (0x3408fc, s32StartRCalc 0x331774) builds the route
        job from the stored trip (visitor 0x8a4d18) and sends RCFI ActivateRouteCalculation (0x904, opcode 7) to a
        route worker. Returns that message."""
        emu = s.emu; n = len(s.sent)
        o = emu.alloc(0x40); emu.call(0x27b1b4, o); emu.write(o + 0xc, struct.pack('<H', trip))
        emu.call(0x27ec44, s.rif, s.fi_msg(o), max_insns=500_000_000)
        jobs = [m for m, op, fn, ch in s.sent[n:] if fn == 0x904 and ch == 1]
        if not jobs: raise EmuError(f'StartRouteCalculation sent no job: {s.errors[-3:]}')
        return jobs[-1]

    def activate(s, job):
        """The route process takes the job (s32OnActivateRouteCalculation 0x31c514: decode, read visitor
        rc_rcalc_tclReadVisitorActivateRouteCalculation -> ids, start/destination, route options, speed profiles).
        An empty object at proc+0x1c0 instead of the stub made the route states loop.
        The database id of the job is the DataSetId: the emulated database (rdb_emu: 1) takes it too."""
        emu = s.emu; pr = s.pr; P = struct.pack
        emu.write(pr.r.rdb + 0x598, P('<II', s.dsid, s.dsid))
        for off in (0x668c + 0x10, 0x4474 + 0x38): emu.write(pr.proc + off, P('<I', s.dsid))
        emu.write(pr.proc + 0x2070, P('<I', 1))   # database handle (0x17ca34)
        if not emu.u32(pr.proc + 0x34): emu.write(pr.proc + 0x34, P('<I', s.fk.obj('proc_self')))   # replies
        # the state chart's 'event accepted?' (0x7de394 on proc+0x1c0, absent in the emulated process): no, while
        # the job is taken; elsewhere the original code runs
        busy = [True]
        emu.stub(0x7de394, lambda e: 0 if busy[0] else 'jumped')
        try:
            r = emu.call(0x31c514, pr.proc, job, max_insns=500_000_000) & 0xffffffff
        finally:
            busy[0] = False; s.capture = False   # the route states run next
        if r: raise EmuError(f'ActivateRouteCalculation: {r:#x}')

    def deliver_status(s, updates):
        """Replay the route process's status property updates (rcalc_run res['status']: kind, value bytes, RouteStatus
        vector data) to RIF in their order, as status messages (opcode 8; the opcode 6 handlers 0x2764a0 / 0x276c40
        read no data and only reset the registration): ProcessStatus (rcfi_tclMsgRouteCalculationStatusStatus, 0x902)
        -> 0x278694, RouteStatus (0x903) -> 0x27819c. RIF acts only on properties it is registered to: registration
        table at rif+0x958 (+0x3c RouteStatus, +0x40 ProcessStatus; 1 registering, 2 unregistering, 3 registered,
        4 not registered)."""
        emu = s.emu; s.capture = True; out = []
        # emulator glue: the instruction that marks these two registrations as sent (state 1) is not found yet; the
        # radio is in that state after start-up, and the first status moves both to 3
        reg = s.rif + 0x958
        for off in (0x3c, 0x40):
            if emu.u32(reg + off) == 4: emu.write(reg + off, struct.pack('<I', 1))
        for kind, raw, vec in updates:
            if kind not in ('RouteStatus', 'ProcessStatus'): continue
            o = emu.alloc(0x100, raw)   # a copy of the FI object; its vector gets its own data
            if kind == 'RouteStatus':
                m = emu.alloc(max(len(vec), 8), vec); emu.write(o + 0x54, struct.pack('<III', m, m + len(vec), m + len(vec)))
            fn = 0x278694 if kind == 'ProcessStatus' else 0x27819c
            r = emu.call(fn, s.rif, s.fi_msg(o), max_insns=500_000_000) & 0xffffffff
            out.append((kind, struct.unpack_from('<I', raw, 0x28)[0], r, emu.call(0x278194, emu.u32(emu.u32(s.rif + 0x84c) + 0x2c))))
        return out

    def update_route_info(s):
        """Hand RIF's route-info request (RCFI 0xd01 sent after the RouteStatus, trip handle and route handle) to RI
        (s32UpdateRouteInfoList 0x2353d8): RI attaches the route list, sets RouteInfoStatus PARTIAL and asks the map
        database (thread 0x19, IntNaviFI GetRoadPathInfo 0x602) and thread 0x14 (function 0x142) for the route's
        data. Returns RI's sends: (message copy, a2, function, channel)."""
        emu = s.emu; s.capture = True
        d01 = [m for m, a2, fn, ch in s.sent if fn == 0xd01]
        if not d01: raise EmuError('RIF sent no route-info request (0xd01)')
        k = len(s.sent)
        emu.call(0x2353d8, s.ri, d01[-1], max_insns=2_000_000_000)
        return s.sent[k:]

    def deliver_road_path_info(s, msgs):
        """The map database's GetRoadPathInfo answer to RI: one message (MethodResult, handler 0x234694) or several
        (First 0x234604 / Middle 0x234574 / Last 0x2344e4). All go through 0x234328 with the part as
        0x602 << 16 | opcode << 8: the parser 0x234164 (FI class chosen by that code, 0x857e74) then
        vCreateRouteInfoListSets 0x1a04f0 and, when no answer is pending any more, 0x240288 (each changed route-info
        list -> 0x23fa1c). 0x194660 polls the thread's message queue (+0x40, made by the base init that is replaced
        here; 0x7db9c4 = receive with timeout) for another part of the same answer: answered from `msgs`."""
        emu = s.emu; s.capture = True
        left = [0]
        emu.stub(0x194660, lambda e: 1 if left[0] else 0)
        hs = [0x234694] if len(msgs) == 1 else [0x234604] + [0x234574] * (len(msgs) - 2) + [0x2344e4]
        out = []
        for i, (h, m) in enumerate(zip(hs, msgs)):
            left[0] = len(msgs) - 1 - i
            out.append(emu.call(h, s.ri, m, max_insns=4_000_000_000) & 0xffffffff)
        return out

    def deliver_no_traffic(s, request):
        """Answer RI's IntNaviFI GetSpecificTrafficMessages (0x142, to the traffic event manager edmcomp, thread 0x14)
        as that thread does when it holds no traffic message: MethodResult (handler 0x233b40) = u32, DataSetId, the
        request's fi_tcl_NavPlainPathListSet, an empty fi_tcl_TMInfoListSet (five empty lists), then the request's
        route handle and trip handle bytes (RI finds its route-info list by them, result FI +0x8c). The request is
        DataSetId, path, route handle, trip handle. The u32 at FI +8 is left 0."""
        emu = s.emu; s.capture = True
        n = emu.u32(request + 8); d = bytes(emu.read(emu.u32(request + 4), n)); q = d[0x20:]
        pay = bytes(4) + q[:-2] + bytes(20) + q[-2:]
        h = bytearray(d[:0x20]); h[4:8] = struct.pack('<I', 0x20 + len(pay)); h[0x18:0x1a] = struct.pack('<H', 0x142); h[0x1a] = 7
        # command counter: RI sends with send(message, a2, function, opcode, counter) and keeps the counter (ri+0x724)
        # in its route-info list (+0x1e); the answer's header +0x1c must match (0x233c2c)
        h[0x1c:0x1e] = struct.pack('<H', s.send_args.get(request, [0, 0])[1] & 0xffff)
        dp = emu.alloc(0x28 + len(pay), bytes(h) + pay)
        m = emu.alloc(0x28, struct.pack('<IIIII', 0xbba4e0, dp, 0x20 + len(pay), 1, dp)
                      + bytes.fromhex('10e7c800200000000800000001000000') + bytes(4))
        return emu.call(0x233b40, s.ri, m, max_insns=2_000_000_000) & 0xffffffff

    def get_route_info(s, trip, route=1, segment=0):
        """RCFI GetRouteInfo (function 0x10) as the guidance interface asks it (RGIF: '*** Now Request RouteInfo'
        0x387f20; it takes the result in 0x3880ec): rcfi_tclMsgGetRouteInfoMethodStart (ctor 0x275fc8: TripHandle,
        RouteHandle, TripSegmentNumber) to RIF's handler 0x27dbcc (s32OnGetRouteInfo_Start, the result is built by
        0x27d3dc from RI's route-info lists). Returns the messages RIF sent."""
        emu = s.emu; s.capture = True; P = struct.pack
        o = emu.alloc(0x40); emu.call(0x275fc8, o)
        emu.write(o + 0xc, P('<H', trip)); emu.write(o + 0x14, P('<H', route)); emu.write(o + 0x1c, P('<H', segment))
        k = len(s.sent)
        emu.call(0x27dbcc, s.rif, s.fi_msg(o), max_insns=2_000_000_000)
        return s.sent[k:]

    # client ids put in the headers of messages the emulator delivers by hand. In the radio the channel writes the
    # sender's id (from the OS thread table, 0x387c); here they only have to tell the clients apart.
    APP_RIF, APP_RI = 0x0101, 0x0102

    def rif_start(s):
        """RIF's start-up registrations, by its own state-chart transition rc_rif_tclTransitionToNormalPause (vtable
        0xbe19d0, execute 0x289638(transition, event, chart), RIF at chart+0xa0): it raises the command counter and
        marks 'registering' (1) in the table at rif+0x958 for each property, and sends the UpRegs (opcode 3): 0x10,
        0x23, GuidanceStatus (0x105), RouteInfoStatus (0xe) for trips 1-10 (channel 17, RI), 0xb01, RouteStatus /
        ProcessStatus (0x903 / 0x902) to the route processes, 0xc04. Returns those messages."""
        emu = s.emu; s.capture = True
        chart = emu.alloc(0x100); emu.write(chart + 0xa0, struct.pack('<I', s.rif))
        k = len(s.sent)
        emu.call(0x289638, emu.alloc(0x40), 0, chart, max_insns=200_000_000)
        return s.sent[k:]

    def _header(s, m, src, dst, fn=None):
        """(RCFI, service 0x2c) Write the header fields that the radio's channel writes on send(message, kind, function, opcode, counter)."""
        emu = s.emu; d = emu.u32(m + 4); op, ctr = (s.send_args.get(m) or [0, 0])[:2]
        P = struct.pack
        emu.write(d, bytes(4)); emu.write(d + 0xc, P('<HH', src, dst)); emu.write(d + 0x14, P('<HH', 0x2c, 0))
        if fn is not None: emu.write(d + 0x18, P('<H', fn))
        emu.write(d + 0x1a, bytes([op & 0xff])); emu.write(d + 0x1c, P('<H', ctr & 0xffff))

    def deliver_upreg(s, m):
        """An UpReg of RouteInfoStatus (RCFI 0xe, from rif_start) to RI: RI's dispatcher property
        rc_tclRHDispProperty (ri+0x654, handler 0x219660) finds the trip's rc_rif_tclPropRouteInfoStatus
        (ri+0x654 + 4*trip) by the trip handle, whose rtf_tclProperty handler (0x7ddd38: opcode 3 -> 0x7ddacc)
        stores the sender's message context as a client (list at +0x28, count +0x2c) and sends it the current status.
        Clients are notified again on every change (0x7dce74 marks them, 0x7dd020 sends: slot 8 0x1a5f88, opcode 6,
        addressed by the stored context). Returns the messages sent."""
        emu = s.emu; s.capture = True
        s._header(m, s.APP_RIF, s.APP_RI, fn=0xe)
        k = len(s.sent)
        r = emu.call(0x219660, emu.u32(s.ri + 0x654), m, max_insns=200_000_000) & 0xffffffff
        if r: raise EmuError(f'RouteInfoStatus UpReg: {r:#x} {s.errors[-2:]}')
        return s.sent[k:]

    def status_header(s, m):
        """Fill the header of a status sent by a property (send(message, 6, context, opcode)) from the stored client
        context, as the channel does (context -> header: 0x7da2e4)."""
        emu = s.emu; ctx = s.send_ctx.get(m)
        if ctx is None: raise EmuError('no message context for this send')
        c = emu.alloc(0x20, ctx); emu.call(0x7da2e4, c, m)
        emu.write(emu.u32(m + 4) + 0x1a, bytes([(s.send_args.get(m) or [6])[0] & 0xff]))

    def deliver_route_info_status(s, m):
        """A RouteInfoStatus status (rcfi_tclMsgRouteInfoStatusStatus) to RIF (map: opcode 8 -> 0x278c90). RIF checks
        its registration (rif+0x958: counter per trip at +0x4c, state at +0x60): 1 -> 3 on the first status; then
        (0x33a964, 0x27890c) it answers the GetRouteInfo requests it had parked (rc_rif_tclContextGetRouteInfo,
        0x2760f0 -> 0x27d3dc). Returns the messages sent."""
        emu = s.emu; s.capture = True
        s.status_header(m)
        k = len(s.sent)
        emu.call(0x278c90, s.rif, m, max_insns=2_000_000_000)
        return s.sent[k:]
