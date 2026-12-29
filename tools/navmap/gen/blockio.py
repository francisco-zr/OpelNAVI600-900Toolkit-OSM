"""Road block (navNNNNN.dat) layout model: regions + offset fields, relayout, and an offset-free view.

spans(d, h, end)      -> regions [(start, end, tag)] and offset fields [absolute position of a u16 offset]
relayout(d, h, end, gap=0, order=None) -> new block bytes with regions moved and every offset field fixed
semantic(blk)         -> nested tuples describing the block content without any offsets (for comparison)
All offsets are relative to the block start. Block bytes `blk` start at the block header.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct

SEC_SZ = {1: 8, 2: 24, 3: 24, 4: 6, 5: 12, 6: 4, 7: 12, 8: 4, 9: 12, 10: 4}
LIST_SZ = {1: 2, 2: 2, 3: 4, 4: 4, 5: 4}


def u16(b, o): return struct.unpack_from('<H', b, o)[0]


def header(blk):
    bid, w1, seq, magic, lon, lat = struct.unpack_from('<4Hii', blk, 0)
    shift, hk, hoff, hk2, mask, toff = struct.unpack_from('<BBHHHH', blk, 0x10)
    bits = [b for b in range(16) if mask >> b & 1]
    secs = {b: struct.unpack_from('<HH', blk, toff + 4 * i) for i, b in enumerate(bits)}
    return dict(bid=bid, w1=w1, seq=seq, lon=lon, lat=lat, shift=shift, hk=hk, mask=mask, toff=toff, secs=secs, bits=bits)


def tlv_len(blk, o, cnt, al, where=""):
    q = o
    for _ in range(cnt):
        if q + 2 > len(blk): raise ValueError(f'tlv at {o:#x} cnt {cnt} runs off')
        sz = u16(blk, q); q += (sz + al - 1) // al * al
    return q - o


def spans(blk):
    h = header(blk); S = []; F = []   # regions, offset fields (absolute positions)

    def add(o, n, tag):
        if n > 0: S.append((o, o + n, tag))
    add(0, 0x1a, 'header'); F.append(0x18)
    add(0x1a, 4 * h['hk'], 'hdrwords')
    add(h['toff'], 4 * len(h['bits']), 'sectab')
    for i, b in enumerate(h['bits']):
        if h['secs'][b][1]: F.append(h['toff'] + 4 * i)
    secs = h['secs']
    first = min(o for o, n in secs.values() if n)
    name_area = (h['toff'] + 4 * len(h['bits']), first)
    for b, (o, n) in secs.items():
        if b in SEC_SZ: add(o, SEC_SZ[b] * n, f'sec{b}')
    if 0 in secs: add(secs[0][0], tlv_len(blk, secs[0][0], secs[0][1], 2), 'sec0')
    if 4 in secs:
        o4, n4 = secs[4]
        for i in range(n4):
            a, bb, n, off = struct.unpack_from('<BBHH', blk, o4 + 6 * i)
            if n < 2: continue
            F.append(o4 + 6 * i + 4); add(off, 4 * (n - 1), 'npairs')
            for j in range(n - 1):
                po, pc = struct.unpack_from('<HH', blk, off + 4 * j)
                if not pc: continue
                F.append(off + 4 * j)
                if j == n - 2: add(po, 2 * pc, 'nlinks')
                else: add(po, tlv_len(blk, po, pc, 2), 'nextra')
    name_fields = []
    if 5 in secs:
        o5, n5 = secs[5]
        for i in range(n5):
            f0, f1, f2, f3, m, off = struct.unpack_from('<6H', blk, o5 + 12 * i)
            k = bin(m).count('1')
            if not k: continue
            F.append(o5 + 12 * i + 10); add(off, 4 * k, 'lheads')
            p = off
            for bit in range(16):
                if m >> bit & 1:
                    lo, lc = struct.unpack_from('<HH', blk, p)
                    if lc:
                        F.append(p)
                        if bit == 0:
                            add(lo, tlv_len(blk, lo, lc, 2), 'list0'); q = lo
                            for _ in range(lc):
                                sz, ty = struct.unpack_from('<HH', blk, q)
                                if ty == 0x3c and sz >= 6: name_fields.append((q + 4, 'name'))
                                if ty == 0x3d and sz >= 8: name_fields.append((q + 6, 'str'))
                                q += sz + (sz & 1)
                        elif bit in LIST_SZ: add(lo, LIST_SZ[bit] * lc, f'list{bit}')
                        else: raise ValueError(f'list bit {bit}')
                    p += 4
    if 7 in secs:
        o7, n7 = secs[7]
        for i in range(n7):
            base = o7 + 12 * i; io, ic, oo, oc, fl, ho = struct.unpack_from('<6H', blk, base)
            if ic: F.append(base); add(io, 2 * ic, 's7in')
            if oc: F.append(base + 4); add(oo, 2 * oc, 's7out')
            bits = [b for b in range(3) if fl >> b & 1]
            if bits:
                F.append(base + 10); add(ho, 4 * len(bits), 's7hdr')
                for j, b in enumerate(bits):
                    to, tc = struct.unpack_from('<HH', blk, ho + 4 * j)
                    if not tc: continue
                    F.append(ho + 4 * j)
                    if b == 2: add(to, tlv_len(blk, to, tc, 2), 's7tlv')
                    else: add(to, 2 * tc, f's7l{b}')
    if 9 in secs:
        o9, n9 = secs[9]
        for i in range(n9):
            for j in range(3):
                po, pc = struct.unpack_from('<HH', blk, o9 + 12 * i + 4 * j)
                if not pc: continue
                F.append(o9 + 12 * i + 4 * j)
                if j < 2: add(po, 2 * pc, f's9l{j}')
                else: add(po, tlv_len(blk, po, pc, 2), 's9tlv')
    for sec in (2, 3):
        if sec not in secs: continue
        o, n = secs[sec]
        pays = sorted({struct.unpack_from('<HH', blk, o + 24 * i + 18) for i in range(n)})
        starts = [po for po, pc in pays if pc]
        for i in range(n):
            po, pc = struct.unpack_from('<HH', blk, o + 24 * i + 18)
            if not pc: continue
            F.append(o + 24 * i + 18); ln = 4 * pc
            nxt = next((x for x in starts if x > po), None)
            if nxt is not None and nxt - po <= 8 * pc and not any(blk[po + ln:nxt]): ln = nxt - po   # keep zero tail
            add(po, ln, f's{sec}pay')
    for f, kind in name_fields:
        v = u16(blk, f)
        if not (name_area[0] <= v < name_area[1]): raise ValueError(f'{kind} ref {v:#x} outside name area')
        if kind == 'name':
            c = blk[v]; ln = sum(blk[v + 2 + 2 * i] for i in range(c)); e = v + 1 + 2 * c + ln + 1
        else:
            e = blk.index(0, v) + 1
        add(v, e + (e & 1) - v, kind)
    return h, merge(S), F, [f for f, k in name_fields]


def merge(S):
    """merge overlapping regions (shared tails); keep touching ones separate"""
    S = sorted(S); out = []
    for a, b, t in S:
        if out and a < out[-1][1]: out[-1] = (out[-1][0], max(out[-1][1], b), out[-1][2])
        elif out and a == out[-1][0] and b == a: continue
        else: out.append((a, b, t))
    return out


def blobs(blk, S, used_end):
    """uncovered non-zero bytes become opaque regions (kept in place in the order)"""
    out = []; x = 0
    for a, b, t in S + [(used_end, used_end, 'end')]:
        if a > x and any(blk[x:a]): out.append((x, a, 'blob'))
        x = max(x, b)
    return out


def relayout(blk, gap=0, order=None, size=None):
    """Rewrite the block with every region moved (gap extra bytes before each, regions after the
    header), fixing all offset fields. order(regions) may reorder the movable regions."""
    h, S, F, NF = spans(blk)
    used = len(bytes(blk).rstrip(b'\0'))
    S = sorted(S + blobs(blk, S, used))
    first = min(o for o, n in h['secs'].values() if n)
    movable = [r for r in S if r[0] >= first]   # header, header words, section table and name heap stay fixed
    if order: movable = order(movable)
    hw = first; out = bytearray(blk[:hw]); newpos = {}
    for a, b, t in movable:
        al = 4 if a % 4 == 0 else 2
        out += bytes(gap)
        while len(out) % al: out += b'\0'
        newpos[(a, b)] = len(out); out += blk[a:b]
    def new_of(v):
        for (a, b), n in newpos.items():
            if a <= v < b or (v == a == b): return n + v - a
        if v == used or v == 0: return None
        return None
    def field_new_pos(f):
        for (a, b), n in newpos.items():
            if a <= f < b: return n + f - a
        if f < hw: return f
        raise ValueError(f'field {f:#x} outside regions')
    bad = []
    for f in F + NF:
        v = u16(blk, f); nv = new_of(v)
        if nv is None:
            if v and v >= first: bad.append((hex(f), hex(v)))
            continue
        struct.pack_into('<H', out, field_new_pos(f), nv)
    # hdr words region position is fixed by the format (offset 0x1a stored at 0x12): keep it first
    total = size or len(blk)
    if len(out) > total: raise ValueError(f'block grew to {len(out):#x} > {total:#x}')
    out += bytes(total - len(out))
    return bytes(out), bad


def semantic(blk):
    """content without offsets: everything a reader can reach through the offset fields"""
    h = header(blk); s = h['secs']; R = {}
    R['hdr'] = (h['bid'], h['w1'], h['seq'], h['lon'], h['lat'], h['shift'], h['mask'], bytes(blk[0x1a:0x1a + 4 * h['hk']]))
    R['counts'] = tuple(sorted((b, n) for b, (o, n) in s.items()))
    def name(o):
        c = blk[o]; hdr = [(blk[o + 1 + 2 * i], blk[o + 2 + 2 * i]) for i in range(c)]; q = o + 1 + 2 * c; out = []
        for lang, ln in hdr: out.append((lang, bytes(blk[q:q + ln]))); q += ln
        return tuple(out)
    def tlvs(o, cnt, al, names=False):
        q = o; out = []
        for _ in range(cnt):
            sz, ty = struct.unpack_from('<HH', blk, q); pay = bytes(blk[q + 4:q + sz])
            if names and ty == 60: pay = ('name', name(u16(blk, q + 4)), pay[2:])
            out.append((ty, pay)); q += (sz + al - 1) // al * al
        return tuple(out)
    for b in (1, 6, 8, 10):
        if b in s: R[f'sec{b}'] = bytes(blk[s[b][0]:s[b][0] + SEC_SZ[b] * s[b][1]])
    if 0 in s: R['sec0'] = tlvs(s[0][0], s[0][1], 2)
    for sec in (2, 3):
        if sec not in s: continue
        o3, n3 = s[sec]; ents = []
        for i in range(n3):
            e = bytes(blk[o3 + 24 * i:o3 + 24 * i + 24]); a, b, c, dd = struct.unpack_from('<4H', e, 16)
            ents.append((e[:18] + e[20:], bytes(blk[b:b + 4 * c]) if c else None))
        R[f'sec{sec}'] = tuple(ents)
    if 4 in s:
        o4, n4 = s[4]; ns = []
        for i in range(n4):
            a, bb, n, off = struct.unpack_from('<BBHH', blk, o4 + 6 * i); prs = []
            for j in range(max(n - 1, 0)):
                po, pc = struct.unpack_from('<HH', blk, off + 4 * j)
                prs.append(tuple(struct.unpack_from(f'<{pc}H', blk, po)) if j == n - 2 else tlvs(po, pc, 2))
            ns.append((a, bb, n, tuple(prs)))
        R['sec4'] = tuple(ns)
    if 5 in s:
        o5, n5 = s[5]; ls = []
        for i in range(n5):
            f0, f1, f2, f3, m, off = struct.unpack_from('<6H', blk, o5 + 12 * i); lists = []; p = off
            for bit in range(16):
                if m >> bit & 1:
                    lo, lc = struct.unpack_from('<HH', blk, p); p += 4
                    if bit == 0: lists.append(tlvs(lo, lc, 2, True))
                    else: lists.append(bytes(blk[lo:lo + LIST_SZ[bit] * lc]))
            ls.append((f0, f1, f2, f3, m, tuple(lists)))
        R['sec5'] = tuple(ls)
    if 7 in s:
        o7, n7 = s[7]; es = []
        for i in range(n7):
            io, ic, oo, oc, fl, ho = struct.unpack_from('<6H', blk, o7 + 12 * i); parts = []
            for j, b in enumerate([b for b in range(3) if fl >> b & 1]):
                to, tc = struct.unpack_from('<HH', blk, ho + 4 * j)
                parts.append(tlvs(to, tc, 2) if b == 2 else bytes(blk[to:to + 2 * tc]))
            es.append((bytes(blk[io:io + 2 * ic]), bytes(blk[oo:oo + 2 * oc]), fl, tuple(parts)))
        R['sec7'] = tuple(es)
    if 9 in s:
        o9, n9 = s[9]; es = []
        for i in range(n9):
            prs = [struct.unpack_from('<HH', blk, o9 + 12 * i + 4 * j) for j in range(3)]
            es.append((bytes(blk[prs[0][0]:prs[0][0] + 2 * prs[0][1]]), bytes(blk[prs[1][0]:prs[1][0] + 2 * prs[1][1]]),
                       tlvs(prs[2][0], prs[2][1], 2) if prs[2][1] else ()))
        R['sec9'] = tuple(es)
    return R
