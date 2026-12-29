"""Function bounds from .eh_frame and address-reference search for ProcNav.elf (MIPS IV, O64, LE)."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import os, bisect, pickle, struct
from elftools.elf.elffile import ELFFile
from capstone import Cs, CS_ARCH_MIPS, CS_MODE_MIPS64, CS_MODE_LITTLE_ENDIAN
ELF = navpaths.ELF
CACHE = os.path.join(navpaths.WORK, 'emu/procnav_funcs.pkl')
def load():
    f = open(ELF, 'rb'); e = ELFFile(f)
    text = e.get_section_by_name('.text'); base = text.header.sh_addr; code = text.data()
    if os.path.exists(CACHE): funcs = pickle.load(open(CACHE, 'rb'))
    else:
        funcs = eh_funcs(e); pickle.dump(funcs, open(CACHE, 'wb'))
    return e, base, code, funcs
def _uleb(b, i):
    r = sh = 0
    while True:
        x = b[i]; i += 1; r |= (x & 0x7f) << sh; sh += 7
        if x < 0x80: return r, i
def _ptr(b, i, enc, addr):
    fmt = enc & 0x0f; app = enc & 0x70
    if enc == 0x50:                      # aligned absolute pointer
        i = (i + 3) & ~3; v = struct.unpack_from('<I', b, i)[0]; return v, i + 4
    if fmt in (0, 3): v = struct.unpack_from('<I', b, i)[0]; n = 4
    elif fmt == 0x0b: v = struct.unpack_from('<i', b, i)[0]; n = 4
    elif fmt == 2: v = struct.unpack_from('<H', b, i)[0]; n = 2
    elif fmt == 0x0a: v = struct.unpack_from('<h', b, i)[0]; n = 2
    else: raise ValueError(hex(enc))
    if app == 0x10: v += addr + i
    return v & 0xffffffff, i + n
def eh_funcs(e):
    sec = e.get_section_by_name('.eh_frame'); b = sec.data(); addr = sec.header.sh_addr
    cies = {}; out = []; i = 0
    while i + 4 <= len(b):
        ln = struct.unpack_from('<I', b, i)[0]
        if ln == 0: i += 4; continue
        start = i + 4; end = start + ln; cid = struct.unpack_from('<I', b, start)[0]
        if cid == 0:                     # CIE
            j = start + 5; aug = b[j:b.index(0, j)].decode(); j += len(aug) + 1
            _, j = _uleb(b, j); j += 1; _, j = _uleb(b, j)   # code align (uleb), data align (sleb, 1 byte here), RA
            fde_enc = 0
            if aug.startswith('z'):
                _, j = _uleb(b, j)
                for ch in aug[1:]:
                    if ch == 'R': fde_enc = b[j]; j += 1
                    elif ch == 'L': j += 1
                    elif ch == 'P': penc = b[j]; j += 1; _, j = _ptr(b, j, penc, addr)
            cies[i] = fde_enc
        else:
            enc = cies[start - cid]
            pc, j = _ptr(b, start + 4, enc, addr); rng, j = _ptr(b, j, enc & 0x0f, addr)
            out.append((pc, pc + rng))
        i = end
    return sorted(set(out))
def func_of(funcs, addr):
    i = bisect.bisect_right(funcs, (addr, 1 << 40)) - 1
    return funcs[i] if i >= 0 and funcs[i][0] <= addr < funcs[i][1] else None
def refs_to(base, code, target):
    """Find lui/addiu (or ori) pairs that build `target` within 16 instructions."""
    hi = ((target + 0x8000) >> 16) & 0xffff; lo = target & 0xffff
    hits = []
    for off in range(0, len(code), 4):
        w = struct.unpack_from('<I', code, off)[0]
        if w >> 26 == 0x0f and (w & 0xffff) == hi:           # lui rt, hi
            rt = (w >> 16) & 31
            for j in range(1, 17):
                if off + 4 * j >= len(code): break
                w2 = struct.unpack_from('<I', code, off + 4 * j)[0]
                op = w2 >> 26
                if op in (0x09, 0x19, 0x23, 0x27, 0x0d, 0x2b, 0x20, 0x24, 0x21, 0x25, 0x37, 0x3f) and (w2 >> 21) & 31 == rt and (w2 & 0xffff) == (lo if op != 0x0d else target & 0xffff):
                    hits.append(base + off + 4 * j); break
    return hits
def callers(base, code, target):
    """Addresses of jal instructions to target."""
    w = 0x0c000000 | ((target >> 2) & 0x03ffffff)
    out = []; pat = struct.pack('<I', w); i = code.find(pat)
    while i >= 0:
        if i % 4 == 0: out.append(base + i)
        i = code.find(pat, i + 1)
    return out
def dis(code, base, a, b):
    md = Cs(CS_ARCH_MIPS, CS_MODE_MIPS64 | CS_MODE_LITTLE_ENDIAN)
    return [(i.address, i.mnemonic, i.op_str) for i in md.disasm(code[a - base:b - base], a)]
