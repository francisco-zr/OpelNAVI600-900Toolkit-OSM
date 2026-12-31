"""The guidance component (components/guidance, threads made by 0x357674) in the emulator, after the route chain of
guide_chain.py:

- RGIF, rg_tclRGInterface (thread / application 0x1f; ctor 0x38fc9c, 0x35c bytes; message map 0x3830e0): the
  guidance FI server (rgfi, service 0x1f: StartGuidance 0x101, StopGuidance 0x102, ChangeGuidanceMode 0x104,
  property GuidanceStatus 0x105) and RCFI client of RIF (GetRouteInfo 0x10, RouteInfoStatus 0xe);
- RG, rg_tclRouteGuidance (0x20; ctor 0x426378, 0x5cc bytes; map 0x424534): the guidance worker (manoeuvres,
  NextManeuverDescriptor 0x141 ...; position from posfi 0x1e);
- SPEECH, rg_tclSpeech (0x23; ctor 0x35f7e4, 0x57c bytes; map 0x3592f8): voice output.

Each is built like the component does it: ctor(thread, application, component), the thread's init (vtable slot 13)
with the radio's base init (channels, property server, dispatcher, system state chart), then brought to system
state Normal (RouteInfo.system_state). Before that the component's static constructors run (.ctors entries 68-78: the memory
pool 0xfc1870, containers such as 0xfc19a8 ...). Messages reach a thread through its own message dispatcher
(RouteInfo.dispatch), found by the target application of the header.

With positioning (pos_emu) the chain runs: start(pc) delivers the threads' start-up requests (positioning's
NavPosition / ExtrapolatedPositions, the system manager's MediumAvail, which pos_emu answers), ServiceStatus for the
services they watch, and RIF's GuidanceStatus registration; start_guidance(trip) sends StartGuidance. RGIF checks
that the trip is Tracked (RIF's TripStatus: the trip was created from the vehicle position and the car is on the
route) and hands the route to RG; RG then serves the manoeuvre properties (subscribe) and updates them from every
NavPosition. Voice output (SPEECH -> cmb_voicefi, application 0x12) waits for the voice service, not emulated.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct
from rdb_emu import EmuError

CTORS = 0xfb0050                 # .ctors
GUIDANCE_CTORS = range(68, 79)   # the guidance component's entries (0x35d6d4 ... 0x44b0c8)
RGIF, RG, SPEECH = 0x1f, 0x20, 0x23
HMI = 0x7e                       # the client that starts guidance and watches its properties (as the HMI does)
SM = 0x22                        # navigation system manager (not emulated; pos_emu answers its MediumAvail)
# RG's properties (rgfi, service 0x1f; ids from the FI classes' function slot): UpReg to RG, status opcode 6
PROPS = {0x121: 'DistanceToNextManeuver', 0x122: 'TurnToInfo', 0x141: 'NextManeuverDescriptor',
         0x142: 'NextMapManeuverDescriptor', 0x143: 'SignPostAndLaneInfo', 0x150: 'CurrentGuidanceDescriptor',
         0x151: 'NextGuidanceDescriptors', 0x152: 'DistanceToCurrentManoeuvre', 0x191: 'CurrentLaneInfo'}
THREADS = ((RGIF, 'RGIF', 0x35c, 0x38fc9c), (SPEECH, 'SPEECH', 0x57c, 0x35f7e4), (RG, 'RG', 0x5cc, 0x426378))


class Guidance:
    def __init__(s, ri, others=None):
        """ri: rcalc's RouteInfo (RIF, RI, channels); others: {application id: thread object} of further emulated
        threads (e.g. the map database) that messages can be delivered to."""
        s.ri = ri; emu = s.emu = ri.emu; fk = ri.fk
        # OS mutex lock (0x7f9cd0, retried while interrupted): granted, one emulated thread runs at a time
        emu.syscalls.setdefault(0x10120213, lambda e: 0)
        for i in GUIDANCE_CTORS:
            emu.call(emu.u32(CTORS + 4 * i), max_insns=5_000_000)
        app = fk.obj('gd_app', impl={9: lambda e: ri.factory})   # application: slot 9 = channel factory
        k0 = len(ri.sent)
        # the process application (rtf application, vtable 0xbb9c38; the component's +0x28, thread +0x1d0): FI
        # versions (slot 35) for the guidance threads' decoding and encoding (0x357bd8)
        comp = fk.component('gd_comp')
        s.threads = {}
        for app_id, name, size, ctor in THREADS:
            # (thread, application, component); RG also gets the SPEECH thread (0x357674 -> 0x426378, kept at +0x298,
            # read by 0x3f3808 when guidance starts)
            extra = (s.threads[SPEECH],) if app_id == RG else ()
            o = emu.alloc(size); emu.call(ctor, o, app, comp, *extra, max_insns=100_000_000)
            ri.real_base.add(o)   # the radio's base init: channels from the factory, system state chart (slot 48)
            if not emu.u32(o + 8): emu.write(o + 8, struct.pack('<I', emu.alloc(16, name.encode() + b'\0')))
            s.threads[app_id] = o
        for app_id, name, size, ctor in THREADS:
            o = s.threads[app_id]; ne = len(ri.errors)
            r = emu.call(emu.u32(emu.u32(o) + 13 * 4), o, max_insns=500_000_000) & 0xffffffff
            if r: raise EmuError(f'{name} init: {r:#x} {ri.errors[ne:][-3:]}')
        s.route = {0x21: ri.rif, 0x34: ri.ri, **s.threads, **(others or {})}
        for app_id, name, size, ctor in THREADS:
            ri.system_state(s.threads[app_id])
        s.startup = [m for m, *_ in ri.sent[k0:]]   # the threads' own registrations, delivered by start()

    def deliver(s, m):
        """Hand message m to the thread its header addresses (target application, +2). Returns (dispatcher result,
        messages sent meanwhile); None if that application is not emulated."""
        dst, = struct.unpack('<H', s.emu.read(s.emu.u32(m + 4) + 2, 2))
        t = s.route.get(dst)
        return None if t is None else s.ri.dispatch(t, m)

    def _hdr(s, m):   # source, target, service, function, opcode
        h = s.emu.read(s.emu.u32(m + 4), 0x20)
        return struct.unpack_from('<HH', h, 0) + struct.unpack_from('<H', h, 0x14) + struct.unpack_from('<H', h, 0x18) + (h[0x1a],)

    def start(s, pc, log=lambda *a: None):
        """Join the positioning threads (pos_emu.Positioning pc, whose pump then routes everything): deliver the
        guidance threads' start-up requests to positioning and the system manager, what positioning had for them,
        a ServiceStatus 'available' for each service their maps watch (type 0x44; services nobody emulates, such as
        SPEECH's voice service or RG's TEA and STAT, then get requests that stay in pc.unrouted) and RIF's
        GuidanceStatus registration (sent at RIF's start-up), and RIF's answer to the GetRouteInfo guide_chain made
        as the guidance interface."""
        ri = s.ri; s.pc = pc
        pc.route.update(s.route); pc.route.update(pc.threads)
        early = [m for m in s.startup if s._hdr(m)[1] in pc.threads or s._hdr(m)[1:3] == (SM, 0x16)]
        early += [m for h, m in pc.unrouted if h[1] in s.threads]
        pc.unrouted[:] = [(h, m) for h, m in pc.unrouted if h[1] not in s.threads]
        pc.pump(early)
        for app, o in s.threads.items():
            for svc in sorted({sv for t, sv, f, op, h in ri.message_map(o) if t == 0x44 and sv != 0xffff}):
                srv = [d for (a, d, v) in ri.channels if a == app and v == svc]
                pc.pump([ri.service_status(srv[0] if srv else 0x99, app, svc, 0)])
                log(f'ServiceStatus {svc:#x} to {app:#x}')
        gs = [m for m, a2, fn, ch in ri.sent if ch == 'to_0x1f' and fn == 0x105 and s._hdr(m)[0] == 0x21]
        gri = [m for m, a2, fn, ch in ri.sent if ch == 'reply_0x1f' and fn == 0x10]   # guide_chain's GetRouteInfo
        pc.pump(gs[-1:] + gri[-1:])

    def start_guidance(s, trip, segment=1):
        """rgfi StartGuidance (MethodStart ctor 0x382af8: +0xc trip handle, +0x14 trip segment) from the HMI.
        Returns RGIF's answer: (opcode, payload); 7 = started, 8 = error (last u8: 0xd 'RCCOMP error')."""
        emu = s.emu; ri = s.ri; k = len(ri.sent)
        o = emu.alloc(0x80); emu.call(0x382af8, o)
        emu.write(o + 0xc, struct.pack('<H', trip)); emu.write(o + 0x14, struct.pack('<H', segment))
        s.pc.pump([ri.request(HMI, RGIF, RGIF, ri.fi_msg(o, svc=RGIF), 0x101, 2)])
        res = [m for m, *_ in ri.sent[k:] if s._hdr(m)[:2] == (RGIF, HMI) and s._hdr(m)[3] == 0x101]
        if not res: return None, b''
        m = res[-1]; return s._hdr(m)[4], emu.read(emu.u32(m + 4) + 0x20, emu.u32(m + 8) - 0x20)

    def subscribe(s, fns=PROPS):
        """UpReg (opcode 3) of the HMI to RG's properties fns (RGIF serves only GuidanceStatus and GuidanceMode;
        RG serves the manoeuvre properties itself). The message carries no data: an empty rgfi message (the
        GuidanceStatusGet class, ctor 0x90f054) with its header rewritten by the channel. Returns RG's first
        statuses [(function, opcode, payload)]."""
        emu = s.emu; ri = s.ri; out = []
        for f in fns:
            o = emu.alloc(0x20); emu.call(0x90f054, o); k = len(ri.sent)
            s.pc.pump([ri.request(HMI, RG, RGIF, ri.fi_msg(o, svc=RGIF), f, opcode=3)])
            out += s.statuses(ri.sent[k:])
        return out

    def statuses(s, sends):
        """RG's property statuses to the HMI among sends: [(function, opcode, payload)]."""
        out = []
        for m, *_ in sends:
            src, dst, svc, fn, op = s._hdr(m)
            if (src, dst, svc) == (RG, HMI, RGIF):
                out.append((fn, op, s.emu.read(s.emu.u32(m + 4) + 0x20, s.emu.u32(m + 8) - 0x20)))
        return out
