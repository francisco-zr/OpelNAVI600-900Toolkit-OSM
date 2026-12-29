import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct, collections
def name_at(blk, p):
    cnt = blk[p]; hdr = [(blk[p + 1 + 2 * i], blk[p + 2 + 2 * i]) for i in range(cnt)]
    q = p + 1 + 2 * cnt; out = []
    for lang, ln in hdr: out.append((lang, blk[q:q + ln].decode('utf-8', 'replace'))); q += ln
    return out
def link_attrs(d, h, k):
    """Return list of (size, type, value) records of link k (1-based) from list bit 0."""
    P = h['P']; o5, _ = h['secs'][5]
    *f, mask, off = struct.unpack_from('<6H', d, P + o5 + 12 * (k - 1))
    if not mask & 1: return []
    lo, lc = struct.unpack_from('<HH', d, P + off)
    # records are (u16 size, u16 type, payload), padded to even length; value = first 4 payload bytes
    out = []; q = P + lo
    for _ in range(lc):
        sz, ty = struct.unpack_from('<HH', d, q)
        out.append((sz, ty, int.from_bytes(d[q + 4:q + min(sz, 8)].ljust(4, b'\0'), 'little')))
        q += sz + (sz & 1)
    return out
def parent_block(d, h):
    """Main-road block of the same sub-tile: own block for mask 0x53f, else section 1 entry 0."""
    if h['mask'] == 0x53f or 1 not in h['secs']: return h['P']
    o, n = h['secs'][1]
    flags = struct.unpack_from('<I', d, h['P'] + o)[0]
    return (flags >> 12) << 12
def link_names(d, h, k):
    blk = d[h['P']:h['P'] + 0x10000]
    pp = parent_block(d, h); pblk = d[pp:pp + 0x10000]
    out = []
    for t, s, v in link_attrs(d, h, k):
        if t == 6:
            try: out.append(name_at(blk, v & 0xffff))
            except IndexError: out.append([(-1, f'<bad offset {v:#x}>')])
    return out
