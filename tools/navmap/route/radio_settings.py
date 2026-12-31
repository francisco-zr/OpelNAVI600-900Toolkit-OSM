"""The radio's route calculation settings: dword values of its registry (registries.uli of the firmware update ISO,
key HKLM\\SOFTWARE\\BLAUPUNKT\\PROCESS\\NAVAPP\\NAVI\\APP_CONFIG\\RCCOMP\\...). The processing thread loads them at
start (0x2193f8 -> 0x218a18, see procnav_emu_README.md); the emulator answers its registry reads from here and
the PC routers take the same values."""
import os, re, sys
import navpaths

# the constructors' values, used by the radio when a key is missing (and by the emulator with EMU_REGISTRY=0)
DEFAULT_UTURN = (100, 100, 100, 120, 120, 120, 120, 120, 90, 90, 90, 100, 100, 100, 100, 100)
_cache = {}


def load_registry(path):
    """{(KEY PATH upper case, VALUE NAME upper case): dword} of a Windows CE registry export"""
    reg = {}; cur = None
    for line in re.split(r'[\r\n]+', open(path, 'rb').read().decode('latin1')):
        m = re.match(r'\s*\[(HKEY_[^\]]*)\]', line)
        if m: cur = m.group(1).upper(); continue
        m = re.match(r'\s*"([^"]+)"\s*=\s*dword:([0-9a-fA-F]{8})', line)
        if m and cur: reg[(cur, m.group(1).upper())] = int(m.group(2), 16)
    return reg


def registry():
    """the radio's registry (navpaths.REGISTRY), or None when it is missing or EMU_REGISTRY=0"""
    if os.environ.get('EMU_REGISTRY') == '0': return None
    p = navpaths.REGISTRY
    if p not in _cache:
        _cache[p] = load_registry(p) if os.path.exists(p) else None
        if _cache[p] is None: print(f'warning: no registry at {p}: route settings left at the defaults', file=sys.stderr)
    return _cache[p]


def value(reg, section, key):
    """value of key in the section as the radio names it ('APP_CONFIG/RCCOMP/CALC/ROSA'), or None"""
    if reg is None: return None
    suf = '\\' + section.replace('/', '\\').upper(); key = key.upper()
    for (sec, k), v in reg.items():
        if k == key and sec.endswith(suf): return v
    return None


def uturn_table():
    """U-turn resistance in seconds indexed by road class (f0 & 7) + 8 * (not urban): the search's table
    (profile +0xd4, filled from proc+0x4354: UTURN_RESISTANCE_URBAN then UTURN_RESISTANCE)"""
    reg = registry(); out = list(DEFAULT_UTURN)
    for half, sec in ((0, 'UTURN_RESISTANCE_URBAN'), (8, 'UTURN_RESISTANCE')):
        for c in range(8):
            v = value(reg, 'APP_CONFIG/RCCOMP/CALC/' + sec, f'ROADCLASS_{c}')
            if v is not None: out[half + c] = v
    return tuple(out)


def uturn_cost(f0, f1, table=None):
    """U-turn resistance of a link from its flag words (urban = f1 bit 6)"""
    t = table or uturn_table()
    return t[(f0 & 7) + 8 * (0 if f1 & 0x40 else 1)]
