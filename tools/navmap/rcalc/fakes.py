"""Fake C++ objects for the emulator: every virtual method is a Python stub that logs the call."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct
from unicorn import UC_PROT_ALL
from unicorn import mips_const as M

FAKE_PAGE = 0x7f000000   # stub addresses for fake vtables (no code there; hooks answer)
FAKE_SIZE = 0x100000
# service -> address of its FI major version (minor at -2) in the application's table (0x11e550)
FI_MAJOR = {0xa: 0xfb74f4, 0x16: 0xfb746c, 0x18: 0xfb74c4, 0x1e: 0xfb740e, 0x1f: 0xfb73b8, 0x2c: 0xfb747c}


class Fakes:
    def __init__(s, emu):
        s.emu = emu
        emu.uc.mem_map(FAKE_PAGE, FAKE_SIZE, UC_PROT_ALL)
        # one code hook for the whole page; each method address is a stub without its own hook
        from unicorn import UC_HOOK_CODE
        emu.uc.hook_add(UC_HOOK_CODE, emu._on_stub, begin=FAKE_PAGE, end=FAKE_PAGE + FAKE_SIZE - 1)
        s.next = FAKE_PAGE
        s.calls = []
        s.names = {}
        s._versions = {}

    def obj(s, name, size=0x400, slots=96, impl=None):
        """Allocate an object of `size` bytes whose vtable has `slots` stubbed methods.

        impl: dict slot -> fn(emu) returning $v0; other slots return 0 and are logged.
        """
        emu = s.emu; impl = impl or {}
        o = emu.alloc(size)
        vt = emu.alloc(4 * slots)
        for i in range(slots):
            a = s.next; s.next += 8
            emu.write(vt + 4 * i, struct.pack('<I', a))
            fn = impl.get(i)
            def run(e, i=i, fn=fn):
                s.calls.append((name, i, hex(e.reg(M.UC_MIPS_REG_RA))))
                return fn(e) if fn else 0
            emu.stub(a, run, hook=False)
        emu.write(o, struct.pack('<I', vt))
        s.names[o] = name
        return o

    def fi_version(s, svc):
        """The FI major version of service svc in this build, as the application gives it (0x11e550, the table
        filled by static constructor 45, 0x177a94: rcfi 0x2c 22, rgfi 0x1f 22, ...); 0xffff (the newest) for the
        services it does not list, as 0x9c9774 answers then."""
        if not s._versions:
            s.emu.call(0x177a94)
            s._versions = {svc: struct.unpack('<H', s.emu.read(a, 2))[0] for svc, a in FI_MAJOR.items()}
        return s._versions.get(svc, 0xffff)

    def component(s, name, impl=None):
        """A fake component object (the CCA application a thread belongs to). Slot 35 (application 0x9c9774:
        (service, register id) -> the FI version the client registered with; a thread decodes and encodes with it)
        answers the build's version of the service: every client of this build registers with it. Properties keep
        the component through a second base at +0x28 (rtf_tclProperty +0x10): that base gets its own fake vtable,
        '<name>_svc' (slot 10 is asked before notifying the clients, slot 14 for a client's interface version; 0 =
        no objection / any)."""
        impl = {35: lambda e: s.fi_version(e.arg(1) & 0xffff), **(impl or {})}
        o = s.obj(name, impl=impl)
        s.emu.write(o + 0x28, struct.pack('<I', s.emu.u32(s.obj(name + '_svc'))))
        return o
