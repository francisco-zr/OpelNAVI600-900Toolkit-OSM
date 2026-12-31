"""After the route: the radio's route interface thread (RIF, with the route-calculation master logic and the trip
handle database) and the route-info worker (RI), run in the same emulator as the route process (rcalc_run).

The route process computes the route in states 1-9 and announces it with its RouteStatus property
(procnav_emu_README.md, "After the route"). In the radio, RIF reads that status, stores the route list in the trip
handle database (THDB) and the RI worker builds the route info (crossroads, names, signposts, instructions) that
guidance uses. Here both threads are made like the radio's application does (0x178954: constructors 0x1a7c50 and
0x193d84, init methods 0x1a8d4c and 0x1a0ad4) with the operating-system parts replaced:

- base thread init 0x173554 (message queue, channels): the radio's own code (RIF, RI and the guidance threads are in
  `real_base`): channels from a fake channel factory, property server, message dispatcher, the thread's system
  state chart (+0x1c0); for other threads a stand-in writes the server channel, property server and dispatcher;
- channels: the radio's header-writing methods with the operating-system send captured (`sent`, see __init__);
- FI versions: the fake components answer the build's version of each service (Fakes.fi_version: rcfi 22 ...);
  messages made here are serialized in it (fi_msg);
- thread priority by name (0x387c): `<NAME>_PRIO` from the registry's APP_THREAD keys;
- registry dwords (0x3e00) are already answered by rcalc_run.Process;
- error/trace prints (0x7f7500 ...) are kept in `errors`.

The stubs are global to the emulator. A route computed with them attached (radio_route(..., via_rif=True)) gave
the same result as without, but the 39-trip validation runs without them.

The radio's own route request chain can also be driven (procnav_emu_README.md, "The route interface thread"):
announce_dataset (RDBAccessibility) -> create_trip (CreateTrip with spot destinations) -> start_route
(StartRouteCalculation: the master builds the route job, FI function 0x904) -> activate (the route process's
s32OnActivateRouteCalculation fills the job that rcalc_run otherwise writes by hand; its answer goes back to RIF).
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
SYS_APP = 0x22   # the application that rules the system state (service 0x1d)
NORMAL = 3       # system state chart state of normal operation


def dataset_id(card=None):
    """The card's DataSetId (cryptnav/data/dataset.cfg, DATASET_ID); the map database announces it."""
    p = os.path.join(navpaths.DATA, 'unpacked', card or navpaths.CARD, 'cryptnav/data/dataset.cfg')
    if not os.path.exists(p): return None
    m = re.search(r"DATASET_ID\{\s*'(\d+)'", open(p, errors='replace').read())
    return int(m.group(1)) if m else None


class RouteInfo:
    def __init__(s, pr):
        s.pr = pr; emu = s.emu = pr.emu; fk = s.fk = pr.fk
        fk.fi_version(0x2c)   # fills the build's FI version table now: client channels read it inside stubs
        s.errors = []
        reg = radio_settings.registry() or {}

        def _prio(e):   # OS: thread priority by thread name
            name = (s_at(e.arg(1)) or '').upper()
            v = next((v for (sec, k), v in reg.items() if k == name + '_PRIO' and sec.endswith('APP_THREAD')), None)
            if v is None: return 0xffffffff
            emu.write(e.arg(2), struct.pack('<I', v)); return 0
        emu.stub(0x387c, _prio)
        emu.stub(0x17a0e8, ret=0)   # make the directories of a log file

        # Messages leave a thread through rtf channels. The emulator's channels are fake objects whose header-writing
        # methods are the radio's own; only the last step, the operating-system send, is captured here:
        # - client side (requests, UpRegs), opened through the application's channel factory (application slot 9;
        #   factory slot 6(src application, target application, service)): slot 4 = 0x7d9310 (function, opcode,
        #   counter -> header), slot 6 = 0x7d9420 (applications, service, register id, command counter, time),
        #   slot 9 = OS send;
        # - server side, the thread's own +0x34 (statuses and results, addressed by the client's message context):
        #   slot 4 = 0x7d9fc4 (context -> header 0x7da2e4, opcode, time), slot 8 = OS send.
        # The header (0x20 bytes): +0 source application, +2 target application, +4 size, +8 version 2, +0xb type
        # 0x45, +0xc source sub-id, +0xe target sub-id, +0x10 time, +0x14 service, +0x16 register id, +0x18 function,
        # +0x1a opcode, +0x1c command counter.
        # s.sent: (message copy, priority, function, 'to_<target application>' or 'reply_<target application>')
        s.sent = []
        s.opened = []      # (source application, target application, service) of each client channel
        s.send_args = {}   # legacy channels (mdb_emu): message copy -> send arguments 4-7 (stack)
        s.send_ctx = {}    # legacy channels: message copy -> context bytes
        s._reg = 0
        s.channels = {}    # (source application, target application, service) -> (client channel, register id)
        tick = [0]

        def _time(e):   # OS: milliseconds since start (message time stamps, timers)
            tick[0] += 10; return tick[0]
        emu.syscalls[0x430064] = _time
        s._tick = tick

        # OS timers (rtf_tclTimer, 0x7ca448: create with callback 0x7ca488, which calls the timer object's slot 7,
        # vOnAlarm; pc's timers send a message to their owner thread from there). Syscall arguments: 8-byte slots
        # at $a0. They fire only when advance() moves the clock.
        s.timers = {}      # handle -> [callback, argument, due time or None, period]
        def _sysarg(e, i): return emu.u32(e.reg(M.UC_MIPS_REG_A0) + 8 * i)
        def _timer_create(e):       # 0x7fb740 (callback, argument, handle pointer)
            h = 0x7100 + len(s.timers); s.timers[h] = [_sysarg(e, 0), _sysarg(e, 1), None, 0]
            emu.write(_sysarg(e, 2), struct.pack('<I', h)); return 0
        def _timer_set(e):          # 0x7fc0c0 (handle, milliseconds, period); 0 stops it
            tm = s.timers.get(_sysarg(e, 0))
            if tm: ms = _sysarg(e, 1); tm[2] = tick[0] + ms if ms else None; tm[3] = _sysarg(e, 2)
            return 0
        def _timer_delete(e):       # 0x7fc070 (handle)
            s.timers.pop(_sysarg(e, 0), None); return 0
        emu.syscalls[0x3f0464] = _timer_create; emu.syscalls[0x420364] = _timer_set
        emu.syscalls[0x400164] = _timer_delete

        def _copy(o):   # a copy of a message object and its data (the sender frees or reuses its own)
            n = emu.u32(o + 8); c = emu.alloc(0x40, emu.read(o, 0x28))
            try:
                d = emu.alloc(n + 8, emu.read(emu.u32(o + 4), n)); emu.write(c + 4, struct.pack('<I', d))
                # kind 1: the handle at +0x10 is the data pointer too (receivers read the header through it)
                if emu.u32(o + 0xc) == 1 and emu.u32(o + 0x10) == emu.u32(o + 4): emu.write(c + 0x10, struct.pack('<I', d))
            except Exception: pass
            return c
        s.copy = _copy

        def _os_send(e, kind):   # client slot 9 / server slot 8: (channel, message, priority)
            c = _copy(e.arg(1)); d = emu.u32(c + 4)
            fn, = struct.unpack('<H', emu.read(d + 0x18, 2)); dst, = struct.unpack('<H', emu.read(d + 2, 2))
            s.sent.append((c, e.arg(2), fn, f'{kind}_{dst:#x}')); return 0

        def _client(src, dst, svc):
            # the client channel (rtf channel 0xc794f0, base ctor 0x7d8528): +8 1 = not registered, 0 = registered;
            # +0x12 service, +0x14 / +0x16 FI major / minor version: the radio's factory takes them from its entry for
            # the service (0x7d8b2c: +8 service, +0xa major, +0xc minor), i.e. the build's version (fi_version; posfi
            # 0x11). Slot 10 (0x7d9060) gives the major: RG decodes PCSELECT's posfi statuses in it (0x42f674 ->
            # 0x357bd8), so 0 made it read garbage counts;
            # slot 2 (0x7e7a14, s32Open: 0 or -1) registers with the service and keeps the register id at +0x18, slot 3
            # (0x7e7970) unregisters. Ours start registered; pc's senders check +8 == 0 (0x4f682c)
            def _register(e):
                emu.write(e.arg(0) + 8, struct.pack('<I', 0)); return 0
            def _unregister(e):
                emu.write(e.arg(0) + 8, struct.pack('<I', 1)); return 0
            c = fk.obj(f'chan_{src:#x}_to_{dst:#x}', impl={2: _register, 3: _unregister, 9: lambda e: _os_send(e, 'to')})
            vt = emu.u32(c); emu.write(vt + 4 * 4, struct.pack('<I', 0x7d9310)); emu.write(vt + 4 * 6, struct.pack('<I', 0x7d9420))
            emu.write(vt + 4 * 10, struct.pack('<I', 0x7d9060))   # FI major version (+0x14)
            s._reg += 1; s.opened.append((src, dst, svc)); s.channels[(src, dst, svc)] = (c, s._reg)
            # registered, source / target application, source sub-id, service, register id, command counter
            emu.write(c + 8, struct.pack('<I', 0)); emu.write(c + 0xc, struct.pack('<6H', src, dst, 0, svc, fk.fi_version(svc), 0))
            emu.write(c + 0x18, struct.pack('<HH', s._reg, 0))
            return c
        s.client = _client

        def _server(app):
            c = fk.obj(f'srv_{app:#x}', impl={8: lambda e: _os_send(e, 'reply')})
            emu.write(emu.u32(c) + 4 * 4, struct.pack('<I', 0x7d9fc4))
            emu.write(c + 0xc, struct.pack('<I', 1)); emu.write(c + 0x10, struct.pack('<H', app))   # opened, application
            return c
        s.server = _server

        # the channel factory (rtf_tclChannelFactory: a second vtable at +8 with the same methods): slot 4 input
        # channel, slot 6 client channel (src application, target application, service), slot 8 server channel
        # (application), slot 10 the communication member id of (application, sub-id, ...) into the u16 its fifth
        # argument points to (0x7d6148 -> 0x7d801c: the system's member table, 0x18-byte entries); pc compares it
        # with application ids (0x4d2070 bMessageIsFrom), so ours is the application id
        def _member(e):
            emu.write(e.arg(4), struct.pack('<H', e.arg(1) & 0xffff)); return 0
        fac = {4: lambda e: fk.obj('chan_in'),
               6: lambda e: _client(e.arg(1) & 0xffff, e.arg(2) & 0xffff, e.arg(3) & 0xffff),
               8: lambda e: _server(e.arg(1) & 0xffff), 10: _member}
        s.factory = fk.obj('chan_factory', impl=fac)
        emu.write(s.factory + 8, struct.pack('<I', emu.u32(fk.obj('chan_factory_if', impl=fac))))
        s.real_base = set()   # threads whose base init runs the radio's code (channels from the factory)

        def _send(e, k=1):   # legacy channel slot 4 (mdb_emu's outgoing channels): the arguments as given
            c = _copy(e.arg(1))
            s.sent.append((c, e.arg(2), e.arg(3), k)); s.send_args[c] = [e.arg(i) for i in range(4, 8)]
            if e.arg(3) >= 0x10000: s.send_ctx[c] = emu.read(e.arg(3), 0x18)
            return 0
        s._send = _send

        def _base_init(e):
            o = e.arg(0)
            if o in s.real_base: return 'jumped'
            emu.write(o + 0x1c0, struct.pack('<I', fk.obj('chan_in')))
            if not emu.u32(o + 0x34):   # the thread's own (server side) channel
                emu.write(o + 0x34, struct.pack('<I', _server(struct.unpack('<H', emu.read(o + 0x46, 2))[0])))
            if not emu.u32(o + 0x38):   # the thread's property server, as 0x7e5b74 makes it (ctor 0x7dbdcc, written
                # here because a stub must not call emulated code): vtable, id (+0x20), queue (+0x34), property list
                emu.write(o + 0x38, struct.pack('<I', emu.alloc(0x10, struct.pack(
                    '<4I', 0xc77e18, emu.u32(o + 0x20), emu.u32(o + 0x34), 0))))
            if not emu.u32(o + 0x3c):   # the thread's rtf_tclMessageDispatcher, as 0x7e5b74 makes it (ctor 0x7e8664):
                # vtable, id, thread, property server, queue
                emu.write(o + 0x3c, struct.pack('<I', emu.alloc(0x18, struct.pack(
                    '<5I', 0xc79870, emu.u32(o + 0x20), o, emu.u32(o + 0x38), emu.u32(o + 0x34)))))
            if not emu.u32(o + 0x1d4):   # channel factory (the application's slot 9)
                emu.write(o + 0x1d4, struct.pack('<I', s.factory))
            return 0
        emu.stub(0x173554, _base_init)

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
        s.app = fk.obj('app_threads', impl={9: lambda e: s.factory})   # slot 9: the channel factory
        emu.write(s.app + 0x30, struct.pack('<I', pr.proc)); emu.write(s.app + 0x5c, struct.pack('<I', 1))
        emu.write(s.app + 0x58, struct.pack('<I', fk.obj('tmc_worker', size=0x6e40)))

        s.rif = emu.alloc(RIF_SIZE)
        emu.call(0x1a7c50, s.rif, s.app, fk.component('rif_arg'), RDB_OBJ, GLOBAL_FB7530)
        if os.environ.get('EMU_REAL_BASE', '1') != '0': s.real_base.add(s.rif)
        r = emu.call(0x1a8d4c, s.rif, max_insns=200_000_000)
        if r & 0xffffffff: raise EmuError(f'RIF init: {r:#x} {s.errors[-3:]}')

        s.ri = emu.alloc(RI_SIZE)
        emu.call(0x193d84, s.ri, s.app, 0x34, fk.component('ri_arg'), RDB_OBJ, GLOBAL_FB7530)
        if os.environ.get('EMU_REAL_BASE', '1') != '0': s.real_base.add(s.ri)
        if not emu.u32(s.ri + 8): emu.write(s.ri + 8, struct.pack('<I', emu.alloc(16, b'RI_WORKER\0')))   # thread name
        r = emu.call(0x1a0ad4, s.ri, max_insns=200_000_000)
        if r & 0xffffffff: raise EmuError(f'RI init: {r:#x} {s.errors[-3:]}')

    # ---- the route request chain ------------------------------------------------------------------------------
    def fi_msg(s, obj, ver=None, svc=0x2c):
        """Serialize an FI object into a new message (0x875fd4), in the build's FI version of service svc (rcfi
        0x2c by default), the version the receiving thread decodes with (its component's slot 35)."""
        if ver is None: ver = s.fk.fi_version(svc)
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
            # +0x58: index in the object point list (one, below); +0x60: index in the access point list, which
            # stays empty: 0xffff (none; guidance's destination list 0x451238 indexes the list otherwise)
            emu.write(o + 0x60, P('<H', 0xffff))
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
        """CreateTrip (FI function 5) with one trip segment and one route definition; returns the trip number.
        start None: the trip starts at the vehicle position (FI +8 = 1, the start location stays empty; the THDB
        visitor 0x28c05c refuses a start location then, 0x231, and its absence otherwise, 0x22f). RIF takes the
        position of its last NavPosition, and only such trips (trip object +8, copied by 0x28bd18) are compared with
        the vehicle position (NavPosition handler 0x279028 -> 0x278f4c -> route list 0x272060): TripStatus 'tracked',
        which StartGuidance needs."""
        emu = s.emu; shares = {k: v for k, v in (shares or {'fast': 100}).items() if v}
        fi = emu.alloc(0x80); emu.call(0x27ae88, fi)
        if start is None: emu.write(fi + 8, b'\1')
        else: emu.call(0x977d70, fi + 0x10, 1)                              # start location: one criterion
        emu.call(0x8dac0c, fi + 0x54, 1); seg = s._vec(fi + 0x54, 0, 0x14)  # trip segment: one destination
        emu.call(0x99f2f8, seg + 4, 1); loc = s._vec(seg + 4, 0, 0x14); emu.call(0x977d70, loc + 4, 1)
        emu.call(0x8d6944, fi + 0x64, 1); rd = s._vec(fi + 0x64, 0, 0x14)   # route definition: options per segment
        emu.call(0x99aa9c, rd + 4, 1); rsd = s._vec(rd + 4, 0, 0x38)
        emu.call(0x8ce434, rsd + 0x28, len(shares))
        for i, (k, v) in enumerate(shares.items()):
            cr = emu.call(0x26fedc, rsd + 0x28, i)
            emu.write(cr + 8, struct.pack('<I', CRITERIA[k])); emu.write(cr + 0xc, bytes([v]))
        if start is not None: s._bin_criterion(s._vec(fi + 0x10, 0, 24), s._spot(start))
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
        jobs = [m for m, op, fn, ch in s.sent[n:] if fn == 0x904 and ch == 'to_0x1e']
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
        # the process's server channel: its answer to the job (ActivateRouteCalculation MethodResult, sent when the
        # job is taken, 0x31c95c) goes to RIF
        if not emu.u32(pr.proc + 0x34): emu.write(pr.proc + 0x34, P('<I', s.server(0x1e)))
        # the state chart's 'event accepted?' (0x7de394 on proc+0x1c0, absent in the emulated process): no, while
        # the job is taken; elsewhere the original code runs
        busy = [True]
        emu.stub(0x7de394, lambda e: 0 if busy[0] else 'jumped')
        k = len(s.sent)
        try:
            r = emu.call(0x31c514, pr.proc, job, max_insns=500_000_000) & 0xffffffff
        finally:
            busy[0] = False
        if r: raise EmuError(f'ActivateRouteCalculation: {r:#x}')
        # RIF takes the answer (0x27560c)
        for m in [m for m, a2, fn, ch in s.sent[k:] if fn == 0x904 and ch == 'reply_0x21']:
            s.dispatch(s.rif, m)
        s.capture = False   # the route states run next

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
        # the thread answers through its server channel; the header comes from the request (RI checks the command
        # counter it keeps in its route-info list +0x1e against header +0x1c, 0x233c2c)
        m = s.reply(0x14, request, s.message(pay), opcode=7)
        return emu.call(0x233b40, s.ri, m, max_insns=2_000_000_000) & 0xffffffff

    def get_route_info(s, trip, route=1, segment=0):
        """RCFI GetRouteInfo (function 0x10) as the guidance interface asks it (RGIF: '*** Now Request RouteInfo'
        0x387f20; it takes the result in 0x3880ec): rcfi_tclMsgGetRouteInfoMethodStart (ctor 0x275fc8: TripHandle,
        RouteHandle, TripSegmentNumber) to RIF's handler 0x27dbcc (s32OnGetRouteInfo_Start, the result is built by
        0x27d3dc from RI's route-info lists). Returns the messages RIF sent."""
        emu = s.emu; s.capture = True; P = struct.pack
        o = emu.alloc(0x40); emu.call(0x275fc8, o)
        emu.write(o + 0xc, P('<H', trip)); emu.write(o + 0x14, P('<H', route)); emu.write(o + 0x1c, P('<H', segment))
        m = s.request(0x1f, 0x21, 0x2c, s.fi_msg(o), 0x10)   # as RGIF (application 0x1f) sends it to RIF (0x21)
        k = len(s.sent)
        emu.call(0x27dbcc, s.rif, m, max_insns=2_000_000_000)
        return s.sent[k:]

    # ---- messages sent on behalf of threads that are not emulated -----------------------------------------------
    def message(s, payload):
        """A new message object (kind 1: the handle at +0x10 is the data pointer) with an empty 0x20-byte header."""
        n = 0x20 + len(payload); h = bytearray(0x20); h[4:8] = struct.pack('<I', n)
        dp = s.emu.alloc(n + 8, bytes(h) + payload)
        return s.emu.alloc(0x28, struct.pack('<IIIII', 0xbba4e0, dp, n, 1, dp)
                           + bytes.fromhex('10e7c800200000000800000001000000') + bytes(4))

    def service_status(s, src, dst, svc, state=0, reg=None):
        """A ServiceStatus message (header type 0x44; the dispatcher's 0x7e8a28 finds the map entry by service,
        function 0xffff): +0x14 service, +0x16 register id, +0x18 state (0 available, 2 denied, else not available;
        pc 0x4f8244). As the system sends it when a service a thread is client of changes."""
        if reg is None: reg = s.channels.get((dst, src, svc), (0, 0))[1]   # the client's channel to that service
        m = s.message(b''); d = s.emu.u32(m + 4)
        s.emu.write(d, struct.pack('<HH', src, dst)); s.emu.write(d + 8, b'\2\0\0\x44')
        s.emu.write(d + 0x14, struct.pack('<HHB', svc, reg, state))
        return m

    def request(s, src, dst, svc, m, fn, opcode=2, counter=1):
        """Send m as application src does: through a client channel to dst (0x7d9310(channel, message, priority,
        function, opcode, counter, ...) writes the header). Returns the copy that was sent."""
        k = len(s.sent)
        s.emu.call(0x7d9310, s.client(src, dst, svc), m, 7, fn, opcode, counter, 0, 0, 0, 0)
        return s.sent[k][0]

    def reply(s, app, request, m, opcode=7, fn=None):
        """Answer request as application app does: the request's header becomes a message context
        (rc_tclMsgContext, ctor 0x12d8d0; header -> context 0x7da258) that addresses m through a server channel
        (0x7d9fc4(channel, message, priority, context, opcode, ...)). fn: another function of the same client (a
        property's status). Returns the copy that was sent."""
        emu = s.emu; ctx = emu.alloc(0x20); emu.call(0x12d8d0, ctx); emu.call(0x7da258, ctx, request)
        if fn is not None: emu.write(ctx + 0x12, struct.pack('<H', fn))
        k = len(s.sent)
        emu.call(0x7d9fc4, s.server(app), m, 6, ctx, opcode, 0, 0, 0)
        return s.sent[k][0]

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

    def system_state(s, o, state=NORMAL):
        """Bring thread o to a system state as the system state master does (application 0x22, service 0x1d; the
        CCA thread base map 0x10647d0): the thread's start (vtable slot 21, run by its loop 0x7e6748 before the
        first message) sends ConnectTask (function 1) -> its result (opcode 7, event to the system state chart
        +0x1c0) -> TransitionRequest (function 5, status; FI ctor 0x7cab58, +0x10 the state, 3-9) -> the thread
        sends StateReached (function 3) -> its result. Guidance answers requests only in state 3 (StartGuidance:
        0x38bb6c asks 0x7de394(chart, 3))."""
        emu = s.emu
        def sent_since(k, fn): return [m for m, a2, f, ch in s.sent[k:] if ch == f'to_{SYS_APP:#x}' and f == fn]
        k = len(s.sent)
        emu.call(emu.u32(emu.u32(o) + 21 * 4), o, max_insns=500_000_000)
        conn = sent_since(k, 1)
        if not conn: raise EmuError(f'thread {o:#x} sent no ConnectTask')
        s.dispatch(o, s.reply(SYS_APP, conn[-1], s.message(b''), opcode=7))
        fi = emu.alloc(0x40); emu.call(0x7cab58, fi); emu.write(fi + 0x10, struct.pack('<I', state))
        k = len(s.sent)
        s.dispatch(o, s.reply(SYS_APP, conn[-1], s.fi_msg(fi, 1), opcode=6, fn=5))   # system state FI version 1
        done = sent_since(k, 3)
        if done: s.dispatch(o, s.reply(SYS_APP, done[-1], s.message(b''), opcode=7))
        if emu.call(0x7de394, emu.u32(o + 0x1c0), state) != 1:
            raise EmuError(f'thread {o:#x}: system state {state} not reached {s.errors[-3:]}')

    def advance(s, ms):
        """Move the OS clock on by ms milliseconds, firing the timers that fall due in time order (periodic ones
        again). Returns what they sent: [(time, message, ...)] as in self.sent."""
        end = s._tick[0] + ms; out = []
        while True:
            due = [(tm[2], h) for h, tm in s.timers.items() if tm[2] is not None and tm[2] <= end]
            if not due: break
            when, h = min(due); tm = s.timers[h]
            s._tick[0] = max(s._tick[0], when)
            tm[2] = when + tm[3] if tm[3] else None
            k = len(s.sent)
            s.emu.call(tm[0], tm[1], max_insns=500_000_000)
            out += [(when,) + x for x in s.sent[k:]]
        s._tick[0] = max(s._tick[0], end)
        return out

    def message_map(s, thread):
        """The thread's message map as the dispatcher walks it (0x7e8794): vtable slot 15 gives the descriptor
        {base descriptor, entries}; entries of 16 bytes {u8 type tag, u16 service, u16 function, u16 opcode, u32
        handler, u32 this-adjust}, ended by a zero entry. Returns [(tag, service, function, opcode, handler)], the
        thread's own entries first, then its bases'."""
        emu = s.emu; out = []
        d = emu.call(emu.u32(emu.u32(thread) + 15 * 4), thread)
        while d:
            e = emu.u32(d + 4)
            while e:
                tag = emu.read(e, 1)[0]; svc, fn, op = struct.unpack('<HHH', emu.read(e + 2, 6)); h = emu.u32(e + 8)
                if not (tag or svc or fn or h): break
                out.append((tag, svc, fn, op, h)); e += 16
            d = emu.u32(d)
        return out

    def dispatch(s, thread, m, arg=0):
        """A message to a thread as its message loop (0x7e6748) hands it over: the thread's rtf_tclMessageDispatcher
        (+0x3c, slot 2 = 0x7e8e7c) reads the message type (header +0xb: 0x45 service data), service (+0x14), function
        (+0x18) and opcode (+0x1a) and calls the handler from the thread's message map (vtable slot 15). Returns the
        dispatcher's result and the messages sent. The thread gets a copy (the dispatcher frees what it handled), so
        m stays readable."""
        emu = s.emu; s.capture = True; k = len(s.sent)
        r = emu.call(0x7e8e7c, emu.u32(thread + 0x3c), s.copy(m), arg, max_insns=2_000_000_000) & 0xffffffff
        return r, s.sent[k:]

    def deliver_upreg(s, m):
        """An UpReg of RouteInfoStatus (RCFI 0xe, from rif_start) to RI: RI's dispatcher property
        rc_tclRHDispProperty (ri+0x654, handler 0x219660) finds the trip's rc_rif_tclPropRouteInfoStatus
        (ri+0x654 + 4*trip) by the trip handle, whose rtf_tclProperty handler (0x7ddd38: opcode 3 -> 0x7ddacc)
        stores the sender's message context as a client (list at +0x28, count +0x2c) and sends it the current status.
        Clients are notified again on every change (0x7dce74 marks them, 0x7dd020 sends: slot 8 0x1a5f88, opcode 6,
        addressed by the stored context). Returns the messages sent."""
        emu = s.emu; s.capture = True
        k = len(s.sent)
        r = emu.call(0x219660, emu.u32(s.ri + 0x654), m, max_insns=200_000_000) & 0xffffffff
        if r: raise EmuError(f'RouteInfoStatus UpReg: {r:#x} {s.errors[-2:]}')
        return s.sent[k:]

    def deliver_route_info_status(s, m):
        """A RouteInfoStatus status (rcfi_tclMsgRouteInfoStatusStatus) to RIF (map: opcode 8 -> 0x278c90). RIF checks
        its registration (rif+0x958: counter per trip at +0x4c, state at +0x60): 1 -> 3 on the first status; then
        (0x33a964, 0x27890c) it answers the GetRouteInfo requests it had parked (rc_rif_tclContextGetRouteInfo,
        0x2760f0 -> 0x27d3dc). Returns the messages sent."""
        emu = s.emu; s.capture = True
        k = len(s.sent)
        emu.call(0x278c90, s.rif, m, max_insns=2_000_000_000)
        return s.sent[k:]
