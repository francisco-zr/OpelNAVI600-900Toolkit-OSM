"""Run the v2.08 route converter (0x18d6e4) on road blocks, set up once."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct
from procnav_emu import ProcNav, EmuError
ELF = navpaths.ELF
ROOT = os.path.join(navpaths.RNW, 'nav_root.dat')

class Converter:
    def __init__(s):
        emu = s.emu = ProcNav(ELF)
        root = s.root = open(ROOT, 'rb').read()
        def root_rec(t):
            off, cnt = struct.unpack_from('<HH', root, 0x10); p = off
            for _ in range(cnt):
                sz, ty = struct.unpack_from('<HH', root, p)
                if ty & 0x7fff == t: return root[p:p + sz]
                p += sz
        src = emu.alloc(0x100); emu.uc.mem_write(src + 4, struct.pack('<I', emu.alloc(0x3d18, root[:0x3d18])))
        ctab = emu.alloc(0x14); emu.call(0x185134, ctab, src)
        st = emu.alloc(8); emu.call(0x185b14, ctab, st)
        o, n = struct.unpack_from('<II', root_rec(0x2b), 4)
        res2 = emu.alloc(0x2c); emu.call(0x1900a4, res2, 0)
        emu.uc.mem_write(res2, struct.pack('<I', emu.alloc(n, root[o:o + n])))
        s.conv = emu.alloc(0x40); obj50 = emu.alloc(0x2000)
        emu.call(0x187b78, s.conv, obj50)
        emu.call(0x187be4, s.conv, 0x22000, ctab, res2, 0, st)
        s.root_rec = root_rec; s.ctab = ctab
        s.blk = emu.alloc(0x10100); s.key = emu.alloc(16); s.st = emu.alloc(8)
    def convert(s, block: bytes, key8: bytes = bytes(8)) -> bytes:
        emu = s.emu
        emu.uc.mem_write(s.blk, block + bytes(0x10100 - len(block)))
        emu.uc.mem_write(s.key, key8); emu.uc.mem_write(s.st, bytes(8))
        out = emu.call(s.conv and 0x18d6e4, s.conv, s.blk, 0, s.key, s.st)
        if emu.u32(s.st): raise EmuError(f'converter status {emu.u32(s.st):#x}')
        size = struct.unpack_from('<I', emu.read(out + 0x30, 4))[0]
        return emu.read(out, size)
