"""The positioning component (components/pccomp, pc_tclComponent, threads made by 0x4b11e0) in the emulator:

- PCALCDIS, pc_tclThreadPosCalcDispatch (application 0x1a; ctor 0x4d2c80, 0x6e8 bytes): the posfi server's requests;
- DR, pc_tclThreadDeadReckoning (0x1b; 0x4bcda4, 0x12ce0): dead reckoning from the sensors (cmb_sensorfi, service
  0xb, application 0xd: GpsData 0x5, GpsExtData 0x26, OdometerData 0x2, GyroData 0x4, AbsData 0x30 ...);
- LDB, pc_tclThreadLDB (0x1c; 0x4c9b9c, 0x3c8): the map data for matching;
- PRESENT, pc_tclThreadPresentation (0x1d; 0x4eb538, 0xf10);
- HORIZON, pc_tclThreadPositionHorizon (0x25; 0x4dcd00, 0xe44);
- PCSELECT, pc_tclThreadPositionSelection (0x27; 0x4e2544, 0x26b8): chooses the position and publishes posfi
  NavPosition (0x10), which RIF, guidance and TEA read.

Each is built like the component does it, ctor(thread, component, process application), init (vtable slot 13) with
the radio's base init, after the component's static constructors (.ctors 80-280), then brought to system state
Normal (RouteInfo.system_state).

start() answers what the threads ask for when they come up: the services they are clients of become available
(ServiceStatus), and the resource information service (dap_resinffi, application 3) answers their
DefaultDatasetStatus UpRegs with the card's data set, FULL AVAIL (avail 2 -> pc state 3, 0x4f8bc8): LDB loads the
map only then (0x4f88cc). The map library of LDB and DR reads clusters through the RNW data server of mdb_emu.

set_position(loc) is posfi SetPositionByLocation (fn 0x31), as the HMI sets the car's position: a WGS84 position
(descriptor +8 0x7c, data type 0x12) and a spot location from the map (+8 0x79, type 0x15, NavLocationDesc type 1
with nav data type 3; ri_emu._spot). DR's job (pc_tclSetPositionByLocation, vAnalyseLocation 0x4f391c) loads the
spot's cluster, takes the first valid link (0x4efa60) and places the car on it (vSetBestPositionOnOnecell); LDB and
PCSELECT then publish a NavPosition matched to that link (cluster, link, direction, offset, road class).

Sensor input (vdsensor, cmb_sensorfi) is not emulated: DR's dead reckoning cycle (timer function 0x7ff,
s32OnTimerUpdate 0x4c3814) runs only after sensor data; the position stays where set_position put it.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct
from rdb_emu import EmuError

CTORS = 0xfb0050
PC_CTORS = range(80, 281)
THREADS = ((0x1a, 'PCALCDIS', 0x6e8, 0x4d2c80), (0x1b, 'DR', 0x12ce0, 0x4bcda4), (0x1c, 'LDB', 0x3c8, 0x4c9b9c),
           (0x1d, 'PRESENT', 0xf10, 0x4eb538), (0x25, 'HORIZON', 0xe44, 0x4dcd00), (0x27, 'PCSELECT', 0x26b8, 0x4e2544))
DAP_RESINF, DAP_RAWDATA, DATASERVER, SENSORS = 0x3, 0x1, 0x10, 0xd   # applications of the services pc uses
SM = 0x22   # the navigation system manager (intnavifi 0x16 MediumAvail, ...), not emulated


class Positioning:
    def __init__(s, ri, mdb=None):
        """ri: rcalc's RouteInfo; mdb: a mdb_emu.MapDataBase whose RNW data server answers the map library's
        requests."""
        s.ri = ri; emu = s.emu = ri.emu; fk = ri.fk
        emu.syscalls.setdefault(0x10120213, lambda e: 0)
        for i in PC_CTORS:
            emu.call(emu.u32(CTORS + 4 * i), max_insns=20_000_000)
        app = fk.obj('pc_app', impl={9: lambda e: ri.factory})
        # the component's slot 16 carries the map library's synchronous requests to the RNW data server (dap_rnwfi;
        # LDB's and the matching's own clients, 0xb65cd0), which mdb_emu answers from the card files
        comp = fk.component('pc_comp', impl={16: mdb._transceive} if mdb is not None else None)
        s.threads = {}; s.names = {}
        for app_id, name, size, ctor in THREADS:
            o = emu.alloc(size); emu.call(ctor, o, app, comp, max_insns=200_000_000)
            ri.real_base.add(o); s.threads[app_id] = o; s.names[app_id] = name
        for app_id, name, size, ctor in THREADS:
            o = s.threads[app_id]; ne = len(ri.errors)
            r = emu.call(emu.u32(emu.u32(o) + 13 * 4), o, max_insns=1_000_000_000) & 0xffffffff
            if r: raise EmuError(f'{name} init: {r:#x} {ri.errors[ne:][-3:]}')
        for app_id in s.threads:
            ri.system_state(s.threads[app_id])

        s.route = dict(s.threads)   # application -> thread object for pump; callers add theirs (RIF, guidance)
        s.unrouted = []             # messages pump had no thread for (header, message)

    def _hdr(s, m):   # source, target, service, function, opcode
        h = s.emu.read(s.emu.u32(m + 4), 0x20)
        return struct.unpack_from('<HH', h, 0) + struct.unpack_from('<H', h, 0x14) + struct.unpack_from('<H', h, 0x18) + (h[0x1a],)

    def deliver(s, m):
        """Hand message m to the pc thread its header addresses; None if not one of them."""
        t = s.threads.get(s._hdr(m)[1])
        return None if t is None else s.ri.dispatch(t, m)

    def pump(s, msgs, budget=5000):
        """Deliver messages to the threads in s.route and what they send in turn, depth first. The resource
        information service's part is answered here: DefaultDatasetStatus UpRegs get the card's data set, FULL; so is
        the system manager's MediumAvail (intnavifi 0x16, function 0xf27): RG takes its DataSetId from it (0x42dd14 ->
        +0x228) and ignores NavPositions of any other data set ('inval.DatasetId', 0x42f790)."""
        todo = list(msgs)[::-1]
        while todo and budget:
            m = todo.pop(); budget -= 1
            src, dst, svc, fn, op = s._hdr(m)
            if dst == DAP_RESINF and svc == 6 and fn == 7 and op == 3:
                todo.append(s.ri.reply(DAP_RESINF, m, s._dataset_status(), opcode=6)); continue
            if dst == SM and svc == 0x16 and fn == 0xf27 and op == 3:
                todo.append(s.ri.reply(SM, m, s._medium_avail(), opcode=6)); continue
            t = s.route.get(dst)
            if t is None: s.unrouted.append(((src, dst, svc, fn, op), m)); continue
            r, sent = s.ri.dispatch(t, m)
            todo += [mm for mm, *_ in sent][::-1]
        if todo: raise EmuError(f'pump: {len(todo)} messages left')

    def _dataset_status(s, avail=2):
        """dap_resinffi DefaultDatasetStatus (FI ctor 0x6e610; DapDataSetInfo +0x18: medium +0x1c, DataSetId +0x20,
        availability +0x28)."""
        emu = s.emu; fi = emu.alloc(0x40); emu.call(0x6e610, fi)
        emu.write(fi + 0x1c, struct.pack('<II', 1, s.ri.dsid)); emu.write(fi + 0x28, struct.pack('<I', avail))
        return s.ri.fi_msg(fi, svc=6)

    def _medium_avail(s, avail=2):
        """intnavifi MediumAvailStatus (ctor 0x12ded8): +8 MediumId, +0xc DataSetId, +0x14 DataAvailability (as the
        resource information's: 2 full), +0x1c DataAccessEnabled (trace 0x39f4a0)."""
        emu = s.emu; fi = emu.alloc(0x40); emu.call(0x12ded8, fi)
        emu.write(fi + 8, struct.pack('<II', 1, s.ri.dsid)); emu.write(fi + 0x14, struct.pack('<I', avail))
        emu.write(fi + 0x1c, b'\1')
        return s.ri.fi_msg(fi, svc=0x16)

    def start(s, sends):
        """sends: the threads' sends so far (RouteInfo.sent entries since the constructor). Delivers them, then a
        ServiceStatus 'available' for every service a thread's message map has a ServiceStatus entry for (type 0x44),
        from the application the thread's client channel for that service goes to."""
        s.pump([m for m, *_ in sends])
        for app, o in s.threads.items():
            for svc in sorted({sv for t, sv, f, op, h in s.ri.message_map(o) if t == 0x44 and sv != 0xffff}):
                srv = [d for (a, d, v) in s.ri.channels if a == app and v == svc]
                s.pump([s.ri.service_status(srv[0] if srv else 0x99, app, svc, 0)])

    def set_position(s, loc, requester=0x30, delta=0, direction=None):
        """posfi SetPositionByLocation (MethodStart ctor 0x4bbbc0: +8 fi_tcl_LocationDescription, its descriptor
        vector at +0xc (24 bytes each: +8 kind, +0x10 data type, +0x14 value); +0x20 the car's direction, an e8
        angle counterclockwise from north in 1/256 turns (0xff any; taken from loc['heading'], degrees clockwise from
        north, when given: with 'any', DR keeps the link's own direction and a car driving against it is off the
        route for RIF), +0x28
        deltaPos: DR puts the car that many metres back along the road from the point, 0 = at it) to PCALCDIS, from application requester. loc: a spot as for ri_emu._spot. Returns DR's method
        result opcode (7 done, 8 error) and the matched NavPosition messages PCSELECT sent."""
        emu = s.emu; ri = s.ri; k = len(ri.sent); P = struct.pack
        if direction is None:   # 0xff is 'any': a heading just west of north rounds to 0 instead
            direction = round((360 - loc['heading']) % 360 * 256 / 360) % 255 if 'heading' in loc else 0xff
        fi = emu.alloc(0x80); emu.call(0x4bbbc0, fi); emu.call(0x977d70, fi + 0xc, 2)
        lon, lat = (round(v * 2 ** 31 / 180) for v in loc['where'])
        w = emu.alloc(0x20); emu.call(0x28908, w); emu.write(w + 8, P('<i', lon)); emu.write(w + 0x10, P('<i', lat))
        d0 = ri._vec(fi + 0xc, 0, 24); emu.write(d0 + 8, P('<I', 0x7c)); emu.write(d0 + 0x10, P('<II', 0x12, w))
        d1 = ri._vec(fi + 0xc, 1, 24); ri._bin_criterion(d1, ri._spot(loc)); emu.write(d1 + 8, P('<I', 0x79))
        emu.write(fi + 0x20, bytes([direction])); emu.write(fi + 0x28, P('<i', delta))
        s.pump([ri.request(requester, 0x1a, 0x1e, ri.fi_msg(fi, svc=0x1e), 0x31, opcode=2)])
        res = [s._hdr(m)[4] for m, *_ in ri.sent[k:] if s._hdr(m)[:2] == (0x1b, 0x1a) and s._hdr(m)[3] == 0x31]
        nav = [m for m, *_ in ri.sent[k:] if s._hdr(m)[0] == 0x27 and s._hdr(m)[3] == 0x10]
        return (res[-1] if res else None), nav
