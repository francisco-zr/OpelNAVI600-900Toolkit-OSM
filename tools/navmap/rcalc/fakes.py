"""Fake C++ objects for the emulator: every virtual method is a Python stub that logs the call."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct
from unicorn import UC_PROT_ALL
from unicorn import mips_const as M

FAKE_PAGE = 0x7f000000   # stub addresses for fake vtables (no code there; hooks answer)
FAKE_SIZE = 0x100000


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
