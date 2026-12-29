"""Annotated disassembly: strings, doubles, call sizes.  python ann.py addr [addr...] [-n bytes]"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import sys, os, struct
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from elfinfo import *
e, base, code, funcs = load()
FS = dict(funcs)
SECS = [(s.header.sh_addr, s.data()) for s in e.iter_sections() if s.header.sh_addr and s.header.sh_type != 'SHT_NOBITS']
def raw(va, n):
    for a, d in SECS:
        if a <= va < a + len(d): return d[va - a:va - a + n]
def s_at(a):
    d = raw(a, 120)
    if not d: return None
    t = d.split(b'\0')[0]
    if 3 <= len(t) and all(32 <= c < 127 for c in t): return t.decode()
def ann(lo, hi):
    out = []; H = {}
    for a, m, o in dis(code, base, lo, hi):
        note = ''
        p = o.split(', ')
        if m == 'lui': H[p[0]] = int(p[1], 16) << 16
        if m in ('addiu', 'ori') and len(p) == 3 and p[1] in H and p[2].lstrip('-').startswith('0x'):
            v = (H[p[1]] + int(p[2], 16)) & 0xffffffff if m == 'addiu' else H[p[1]] | int(p[2], 16)
            s = s_at(v); note = f'  ; {v:#x}' + (f' {s!r}' if s else '')
        if m == 'ldc1' and '(' in o:
            off, reg = p[1].rstrip(')').split('(')
            if reg in H:
                d = raw((H[reg] + int(off, 16)) & 0xffffffff, 8)
                if d: note = f'  ; = {struct.unpack("<d", d)[0]}'
        if m in ('jal', 'j') and o.startswith('0x'):
            t = int(o, 16)
            if t in FS: note = f'  ; fn {FS[t]-t}B'
        out.append(f'{a:8x}  {m:8s} {o}{note}')
    return out
if __name__ == '__main__':
    args = sys.argv[1:]; n = None
    if '-n' in args: i = args.index('-n'); n = int(args[i + 1], 0); del args[i:i + 2]
    for x in args:
        a = int(x, 16); r = func_of(funcs, a)
        lo, hi = (a, a + n) if n else (r if r else (a, a + 0x100))
        print(f'=== {lo:x}..{hi:x}'); print('\n'.join(ann(lo, hi)))
