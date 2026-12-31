"""The radio's route database (RCalcDatabase, a cache of converted road clusters) running in the emulator.

Only the file reading is replaced: when the firmware asks to load a cluster (0x180668), the block is
taken from the unpacked card, converted by the firmware's own converter (in a second emulator, see
conv.py) and inserted with the database's own insert method.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from procnav_emu import ProcNav, EmuError
from unicorn import mips_const as M
from conv import Converter, ELF, ROOT

RNW = os.path.dirname(ROOT)
RDB_VTABLE = 0xbc54c0
RDB_OBJ = 0xfbf9b8
TRAMP = 0x7fff0100  # in the emulator's return page


class Tiles:
    """navNNNNN.dat files of the region, found by the upper 16 bits of a sub-tile id."""
    def __init__(s):
        s.by_hi = {}
        for f in os.listdir(RNW):
            if f.startswith('nav') and f != 'nav_root.dat':
                with open(os.path.join(RNW, f), 'rb') as fh:
                    tid = struct.unpack('<I', fh.read(4))[0]
                s.by_hi[tid >> 16] = f
        s.cache = {}

    def data(s, f):
        if f not in s.cache:
            s.cache[f] = open(os.path.join(RNW, f), 'rb').read()
        return s.cache[f]

    def block(s, key8):
        """key8 = u32 flags (page in the upper 20 bits), u32 sub-tile id."""
        flags, sid = struct.unpack('<II', key8)
        f = s.by_hi.get(sid >> 16)
        if f is None:
            raise KeyError(f'no file for sub-tile {sid:#x}')
        d = s.data(f)
        page = flags >> 12 << 12
        if struct.unpack_from('<H', d, page)[0] != sid & 0xffff:
            raise KeyError(f'{f} page {page:#x}: block id {struct.unpack_from("<H", d, page)[0]:#x} != {sid & 0xffff:#x}')
        nxt = page + 0x1000
        while nxt < len(d) and not (struct.unpack_from('<H', d, nxt + 6)[0] == 0xb800 and struct.unpack_from('<H', d, nxt + 0x12)[0] == 0x1a):
            nxt += 0x1000
        # no further than the block's own pages: a generated file can have empty pages after a block (relink.py)
        nxt = min(nxt, page + (-(-(sid & 0xffff) // 0x1000)) * 0x1000)
        return f, page, d[page:nxt]


class RDB:
    def __init__(s, cache_size=0x800000, elements=0x800, verbose=False):
        s.verbose = verbose
        emu = s.emu = ProcNav(ELF)
        s.conv = Converter()
        s.tiles = Tiles()
        s.loaded = collections.OrderedDict()
        s.sems = 0
        # OS services used by the database: named semaphores and in-process mutexes.
        emu.stub(0x7fb738, s._sem_create)
        emu.default_syscall = 0xffffffff  # any other OS service fails (e.g. opening log files)
        emu.stub(0x7fbe90, ret=0)  # semaphore wait
        emu.stub(0x7fbe68, ret=0)  # semaphore post
        root = open(ROOT, 'rb').read()
        src = emu.alloc(0x100)
        emu.write(src + 4, struct.pack('<I', emu.alloc(0x3d18, root[:0x3d18])))
        # The database is a global object (0xfbf9b8) built by a static initialiser.
        emu.call(0x179f2c, 1, 0xffff)
        # The time-domain cache (global 0x1064818, static initialiser 0x7ed184 → 0x7ed100). State 9 looks up the
        # time domain of each route link that has one (0x1874bc); without it the lookup dereferences a null pointer.
        emu.call(0x7ed100, 1, 0xffff)
        s.rdb = rdb = RDB_OBJ
        assert emu.u32(rdb) == RDB_VTABLE
        st = s.st = emu.alloc(16)
        emu.call(0x17e0c0, rdb, src, cache_size, elements, 0x21800, 0, 0, st)
        if emu.u32(st):
            raise EmuError(f'RDB init status {emu.u32(st):#x}')
        ctab = emu.u32(rdb + 0x48); res2 = emu.u32(rdb + 0x4c)
        emu.call(0x185b14, ctab, st)
        o, n = struct.unpack_from('<II', s.conv.root_rec(0x2b), 4)
        emu.write(res2, struct.pack('<I', emu.alloc(n, root[o:o + n])))
        # Database "open" (0x17f3ac sets these to the database id after loading the root data,
        # which is done by hand above).
        emu.write(rdb + 0x598, struct.pack('<II', 1, 1))
        s.buf = emu.alloc(0x22000)
        s.keyh = emu.alloc(0x20)
        emu.stub(0x180668, s._load)
        s.st2 = emu.alloc(16)
        emu.stub(TRAMP, s._after_insert)

    def _load(s, emu):
        """Replacement for the cluster loader 0x180668(rdb, key, byte, &status, ...).

        Converts the block and tail-calls the database's insert method 0x1816b0(rdb, size, data,
        key handle, 0x83, &status), which returns to 0x180668's caller.
        """
        key8 = emu.read(emu.arg(1), 8); stp = emu.arg(3)
        try:
            f, page, blk = s.tiles.block(key8)
        except KeyError as ex:
            if s.verbose: print('  load failed:', ex)
            emu.write(stp, struct.pack('<I', 0x21800151))
            return 0
        out = s.conv.convert(blk, key8)
        emu.write(s.buf, out)
        flags, = struct.unpack_from('<I', key8)
        h = s.keyh
        emu.write(h, struct.pack('<IIHH8sIBB', 0xbc54b0, flags, key8[6] | key8[7] << 8, key8[4] | key8[5] << 8,
                                 bytes(8), 0, 0x83, 1))
        sp = emu.reg(M.UC_MIPS_REG_SP)
        # The caller's status word may share the stack slot of the 6th argument, so the insert
        # reports into our own word and returns through a trampoline that copies it back.
        emu.write(s.st2, bytes(8))
        emu.write(sp + 0x20, struct.pack('<q', 0x83))
        emu.write(sp + 0x28, struct.pack('<q', s.st2))
        s.ret = (emu.reg(M.UC_MIPS_REG_RA), stp)
        emu.uc.reg_write(M.UC_MIPS_REG_RA, TRAMP)
        for r, v in zip((M.UC_MIPS_REG_A0, M.UC_MIPS_REG_A1, M.UC_MIPS_REG_A2, M.UC_MIPS_REG_A3), (s.rdb, len(out), s.buf, h)):
            emu.uc.reg_write(r, v)
        emu.uc.reg_write(M.UC_MIPS_REG_PC, 0x1816b0)
        s.loaded[key8] = (f, page, None, len(out))
        if s.verbose: print(f'  load {key8.hex()} {f} page {page:#x} ({len(out)} bytes)')
        return 'jumped'

    def _after_insert(s, emu):
        ra, stp = s.ret
        emu.write(stp, emu.read(s.st2, 4))
        emu.uc.reg_write(M.UC_MIPS_REG_PC, ra)
        return 'jumped'

    def _sem_create(s, emu):
        s.sems += 1
        emu.write(emu.arg(1), struct.pack('<I', 0x100 + s.sems))
        return 0

    def insert(s, key8):
        """Convert the block named by key8 and insert it into the cache; returns the slot."""
        emu = s.emu
        f, page, blk = s.tiles.block(key8)
        out = s.conv.convert(blk, key8)
        emu.write(s.buf, out)
        h = emu.alloc(0x20); emu.call(0x17aac0, h, emu.alloc(8, key8))
        emu.write(s.st, bytes(8))
        slot = emu.call(0x1816b0, s.rdb, len(out), s.buf, h, 0x83, s.st)
        if emu.u32(s.st) or slot == 0xffffffff:
            raise EmuError(f'insert {key8.hex()} status {emu.u32(s.st):#x} slot {slot:#x}')
        s.loaded[key8] = (f, page, slot, len(out))
        return slot

    def get(s, key8):
        """GetCluster through the firmware (0x181364): pointer to the cached converted cluster."""
        emu = s.emu
        h = emu.alloc(0x2c); emu.call(0x17a988, h)
        emu.write(s.st, bytes(8))
        emu.call(0x17dc8c, s.rdb, h, 1, s.st)  # 1 = database id set at open
        k = emu.alloc(16, key8)
        emu.write(s.st, bytes(8))
        p = emu.call(0x181364, s.rdb, h, k, s.st)
        return p, emu.u32(s.st)


if __name__ == '__main__':
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dec'))
    from rnwdec2 import all_blocks
    r = RDB()
    print('RDB initialised')
    d, hs = all_blocks('nav29317.dat')
    tid = struct.unpack_from('<I', d, 0)[0]
    # keys of the blocks referenced by the first block's section 3
    h = hs[0]; so, sc = h['secs'][3]
    keys = [d[h['P'] + so + 24 * i:h['P'] + so + 24 * i + 8] for i in range(sc)]
    for k in keys[:3]:
        p, st = r.get(k)
        f, page, _, n = r.loaded.get(k, (0, 0, 0, 0))
        same = bool(p) and r.emu.read(p, n) == r.conv.convert(r.tiles.block(k)[2], k)
        print(f'lazy: {k.hex()} -> {f} page {page:#x}; GetCluster {p:#x} status {st:#x} same={same}')
    for k in keys[3:]:
        try:
            slot = r.insert(k)
        except Exception as ex:
            print('insert', k.hex(), 'failed:', ex); continue
        p, st = r.get(k)
        f, page, slot, n = r.loaded[k]
        same = p and r.emu.read(p, n) == r.conv.convert(r.tiles.block(k)[2], k)
        print(f'{k.hex()} -> {f} page {page:#x} slot {slot} size {n}; GetCluster {p:#x} status {st:#x} same={same}')
