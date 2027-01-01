"""Road block model: parse a block into plain Python data (no offsets) and encode it again.

Model (dict):
  hdr: dict(w1, w2, magic, lon, lat, shift, hwords(bytes), mask)
  s0: [(type, payload)]                          size/type records
  s1, s6, s8, s10: bytes                         fixed-size entries
  s2, s3: [(head18, tail2, payload|None)]        24-byte entries (offset/count at +18/+20 rebuilt)
  unit2, unit3: bytes per counted payload entry: 4, but 12 in the child list of level-2 blocks (nav00001.dat,
                children = main blocks), where 8 zero bytes follow each entry's 4
  s4: [(b0, b1, n, extras|None, links|None)]     node records; extras = [(type, payload)], links = [u16]
  s5: [(f0, f1, f2, f3, mask, {bit: content})]   links; list0 = [(type, payload)], others bytes
  s7: [(in u16s bytes, out bytes, flags, [part])]  part = bytes or [(type, payload)] for flags bit 2
  s9: [(bytes, bytes, [(type, payload)])]
Name references inside list0 records are resolved: type 0x3c payload -> ('NAME', entry bytes, rest, offset),
type 0x3d payload -> ('STR', head2, string bytes, rest, offset), types 0x71/0x72 payload -> ('NREF', head2, entry
bytes, rest, offset) (0x71/0x72: an object at payload bytes 2-3 in the name heap, seen in level-2 blocks; the
converter reads it). New records may leave the offset out.
  heap: (offset, bytes) of the name heap, between the section table and the first section. Its objects overlap
        and their ends are not always known, so encode(keep_heap=True) writes it back as it was, at the same
        offset, and keeps the original offsets; only names without one are added after it.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct

SEC_SZ = {1: 8, 2: 24, 3: 24, 4: 6, 5: 12, 6: 4, 7: 12, 8: 4, 9: 12, 10: 4}
LIST_SZ = {1: 2, 2: 2, 3: 4, 4: 4, 5: 4}


def u16(b, o): return struct.unpack_from('<H', b, o)[0]


def tlvs(b, o, n):
    out = []; q = o
    for _ in range(n):
        sz, ty = struct.unpack_from('<HH', b, q); out.append((ty, bytes(b[q + 4:q + sz]))); q += sz + (sz & 1)
    return out


def name_entry(b, v):
    c = b[v]; ln = sum(b[v + 2 + 2 * i] for i in range(c)); e = v + 1 + 2 * c + ln
    e = b.index(0, e) + 1        # extra bytes may follow the texts before the NUL
    return bytes(b[v:e])


def _ref(b, ty, pay):
    """list-0 payloads that name an object in the name heap, resolved (see the module notes)"""
    if ty == 0x3c and len(pay) >= 2: return ('NAME', name_entry(b, u16(pay, 0)), pay[2:], u16(pay, 0))
    if ty == 0x3d and len(pay) >= 4: return ('STR', pay[:2], b[u16(pay, 2):b.index(0, u16(pay, 2)) + 1], pay[4:], u16(pay, 2))
    if ty & 0x7fff in (0x71, 0x72) and len(pay) >= 4:      # 0x8071: the same with a 4-byte condition after it
        return ('NREF', pay[:2], name_entry(b, u16(pay, 2)), pay[4:], u16(pay, 2))
    return pay


def parse(b):
    b = bytes(b)
    w0, w1, w2, magic, lon, lat = struct.unpack_from('<4Hii', b, 0)
    shift, hk, hoff, hk2, mask, toff = struct.unpack_from('<BBHHHH', b, 0x10)
    bits = [x for x in range(16) if mask >> x & 1]
    secs = {x: struct.unpack_from('<HH', b, toff + 4 * i) for i, x in enumerate(bits)}
    M = dict(hdr=dict(w1=w1, w2=w2, magic=magic, lon=lon, lat=lat, shift=shift, hk2=hk2, hoff=hoff,
                      hwords=b[0x1a:0x1a + 4 * hk], mask=mask, w0=w0))
    M['counts'] = {x: n for x, (o, n) in secs.items()}
    tend = toff + 4 * len(bits); dstart = min([o for o, n in secs.values() if n and o >= tend] + [len(b)])
    M['heap'] = (tend, b[tend:dstart])
    for x, (o, n) in secs.items():
        if x == 0: M['s0'] = tlvs(b, o, n)
        elif x in (1, 6, 8, 10): M[f's{x}'] = b[o:o + SEC_SZ[x] * n]
        elif x in (2, 3):
            ents = []; ps = sorted(struct.unpack_from('<HH', b, o + 24 * i + 18) for i in range(n))
            ps = [q for q in ps if q[1]]
            gaps = [(p2 - p) / pc for (p, pc), (p2, _) in zip(ps, ps[1:])]
            unit = 12 if gaps and sum(gp == 12 for gp in gaps) * 2 > len(gaps) else 4
            if unit != 4: M[f'unit{x}'] = unit
            for i in range(n):
                e = b[o + 24 * i:o + 24 * i + 24]; po, pc = struct.unpack_from('<HH', e, 18)
                ents.append((e[:18], e[22:24], b[po:po + unit * pc] if pc else None))
            M[f's{x}'] = ents
        elif x == 4:
            ns = []
            for i in range(n):
                b0, b1, nn, off = struct.unpack_from('<BBHH', b, o + 6 * i)
                ex = lk = None
                if nn >= 2:
                    prs = [struct.unpack_from('<HH', b, off + 4 * j) for j in range(nn - 1)]
                    if nn > 2: ex = [tlvs(b, po, pc) for po, pc in prs[:-1]]
                    po, pc = prs[-1]; lk = list(struct.unpack_from(f'<{pc}H', b, po))
                ns.append((b0, b1, nn, ex, lk))
            M['s4'] = ns
        elif x == 5:
            ls = []
            for i in range(n):
                f0, f1, f2, f3, m, off = struct.unpack_from('<6H', b, o + 12 * i); L = {}; p = off
                for bit in range(16):
                    if m >> bit & 1:
                        lo, lc = struct.unpack_from('<HH', b, p); p += 4
                        if bit == 0:
                            recs = []
                            for ty, pay in tlvs(b, lo, lc):
                                try: pay = _ref(b, ty, pay)
                                except (IndexError, ValueError): pass          # an offset that names no object
                                recs.append((ty, pay))
                            L[0] = recs
                        else: L[bit] = b[lo:lo + LIST_SZ[bit] * lc]
                ls.append((f0, f1, f2, f3, m, L))
            M['s5'] = ls
        elif x == 7:
            es = []
            for i in range(n):
                io, ic, oo, oc, fl, ho = struct.unpack_from('<6H', b, o + 12 * i); parts = []
                for j, bb in enumerate([q for q in range(3) if fl >> q & 1]):
                    to, tc = struct.unpack_from('<HH', b, ho + 4 * j)
                    parts.append(tlvs(b, to, tc) if bb == 2 else b[to:to + 2 * tc])
                es.append((b[io:io + 2 * ic], b[oo:oo + 2 * oc], fl, parts))
            M['s7'] = es
        elif x == 9:
            es = []
            for i in range(n):
                prs = [struct.unpack_from('<HH', b, o + 12 * i + 4 * j) for j in range(3)]
                es.append((b[prs[0][0]:prs[0][0] + 2 * prs[0][1]], b[prs[1][0]:prs[1][0] + 2 * prs[1][1]],
                           tlvs(b, prs[2][0], prs[2][1]) if prs[2][1] else []))
            M['s9'] = es
    return M


class _Out:
    def __init__(s): s.b = bytearray(); s.memo = {}
    def align(s, a):
        while len(s.b) % a: s.b.append(0)
    def put(s, data, a=2, share=True):
        """append data (aligned), reuse an identical earlier copy if share"""
        data = bytes(data)
        if not data: return 0
        key = (data, a)
        if share and key in s.memo: return s.memo[key]
        s.align(a); o = len(s.b); s.b += data
        if share: s.memo[key] = o
        return o
    def reserve(s, n, a=4):
        s.align(a); o = len(s.b); s.b += bytes(n); return o


def enc_tlvs(recs, resolve=None):
    out = bytearray()
    for ty, pay in recs:
        if isinstance(pay, tuple): pay = resolve(pay)
        sz = 4 + len(pay); out += struct.pack('<HH', sz, ty) + pay
        if sz & 1: out.append(0)
    return bytes(out)


def encode(M, size=None, keep_heap=False):
    """Bytes of the block. size: page span to pad to (default: as needed, rounded to 4 KiB).
    keep_heap: write the original name heap back unchanged (for original blocks with small changes)."""
    h = M['hdr']; mask = h['mask']
    for x in (2, 3, 4, 5, 8):          # a section filled in a block that had none (links in an empty block)
        if M.get(f's{x}'): mask |= 1 << x
    bits = [x for x in range(16) if mask >> x & 1]
    hk = len(h['hwords']) // 4; toff = 0x1a + 4 * hk
    O = _Out(); O.b += bytes(toff + 4 * len(bits))
    O.b[0x1a:0x1a + 4 * hk] = h['hwords']
    tab = {}
    # name heap: every NAME / STR / NREF object used by list0 records
    keep = keep_heap and M.get('heap') and M['heap'][0] == len(O.b)
    if keep: O.b += M['heap'][1]; O.align(2)
    def known(pay): return pay[-1] if keep and len(pay) == (4 if pay[0] == 'NAME' else 5) else None
    names = {}
    for f0, f1, f2, f3, m, L in M.get('s5', []):
        for ty, pay in L.get(0, []):
            if isinstance(pay, tuple) and known(pay) is None:
                obj = pay[1] if pay[0] == 'NAME' else pay[2]
                if obj not in names: names[obj] = None
    for obj in names:
        names[obj] = O.put(obj, 2, share=False)
        O.align(2)

    def resolve(pay):
        o = known(pay)
        if pay[0] == 'NAME': return struct.pack('<H', names[pay[1]] if o is None else o) + pay[2]
        return pay[1] + struct.pack('<H', names[pay[2]] if o is None else o) + pay[3]

    cnt = lambda x: M['counts'][x]
    if 0 in bits: tab[0] = (O.put(enc_tlvs(M['s0']), 2, False), cnt(0))
    if 1 in bits: tab[1] = (O.put(M['s1'], 4, False), cnt(1))
    ent23 = {}
    def fill23(x, base):
        for i, (head, tail, pay) in enumerate(M[f's{x}']):
            po = O.put(pay, 4) if pay else 0
            O.b[base + 24 * i:base + 24 * i + 24] = head + struct.pack('<HH', po, len(pay) // M.get(f'unit{x}', 4) if pay else 0) + tail
    if 2 in bits:                       # the card puts the child list's payloads right after it
        o2 = O.reserve(24 * cnt(2)); tab[2] = (o2, cnt(2)); fill23(2, o2)
    # nodes
    if 4 in bits:
        o4 = O.reserve(6 * cnt(4), 2); tab[4] = (o4, cnt(4)); pair_slots = []
        for i, (b0, b1, nn, ex, lk) in enumerate(M['s4']):
            off = O.reserve(4 * (nn - 1), 2) if nn >= 2 else 0
            struct.pack_into('<BBHH', O.b, o4 + 6 * i, b0, b1, nn, off)
            pair_slots.append(off)
        for i, (b0, b1, nn, ex, lk) in enumerate(M['s4']):
            if nn > 2:
                for j, recs in enumerate(ex):
                    po = O.put(enc_tlvs(recs), 2) if recs else 0
                    struct.pack_into('<HH', O.b, pair_slots[i] + 4 * j, po, len(recs))
        for i, (b0, b1, nn, ex, lk) in enumerate(M['s4']):
            if nn >= 2:
                po = O.put(struct.pack(f'<{len(lk)}H', *lk), 2) if lk else 0
                struct.pack_into('<HH', O.b, pair_slots[i] + 4 * (nn - 2), po, len(lk))
    if 5 in bits:
        o5 = O.reserve(12 * cnt(5), 4); tab[5] = (o5, cnt(5)); heads = []
        for i, (f0, f1, f2, f3, m, L) in enumerate(M['s5']):
            k = bin(m).count('1'); hd = O.reserve(4 * k, 2) if k else 0
            struct.pack_into('<6H', O.b, o5 + 12 * i, f0, f1, f2, f3, m, hd); heads.append(hd)
        for i, (f0, f1, f2, f3, m, L) in enumerate(M['s5']):
            p = heads[i]
            for bit in range(16):
                if m >> bit & 1:
                    c = L[bit]
                    if bit == 0: data, n = enc_tlvs(c, resolve), len(c)
                    else: data, n = c, len(c) // LIST_SZ[bit]
                    lo = O.put(data, 4 if bit in (3, 4, 5) else 2) if n else 0
                    struct.pack_into('<HH', O.b, p, lo, n); p += 4
    if 6 in bits: tab[6] = (O.put(M['s6'], 4, False), cnt(6))
    if 7 in bits:
        o7 = O.reserve(12 * cnt(7), 2); tab[7] = (o7, cnt(7))
        for i, (ins, outs, fl, parts) in enumerate(M['s7']):
            io = O.put(ins, 2) if ins else 0; oo = O.put(outs, 2) if outs else 0
            ho = O.reserve(4 * len(parts), 2) if parts else 0
            for j, pt in enumerate(parts):
                if isinstance(pt, list): po, pc = (O.put(enc_tlvs(pt), 2) if pt else 0), len(pt)
                else: po, pc = (O.put(pt, 2) if pt else 0), len(pt) // 2
                struct.pack_into('<HH', O.b, ho + 4 * j, po, pc)
            struct.pack_into('<6H', O.b, o7 + 12 * i, io, len(ins) // 2, oo, len(outs) // 2, fl, ho)
    if 8 in bits: tab[8] = (O.put(M['s8'], 2, False), cnt(8))
    if 10 in bits: tab[10] = (O.put(M['s10'], 4, False), cnt(10))
    if 9 in bits:
        o9 = O.reserve(12 * cnt(9), 4); tab[9] = (o9, cnt(9))
        for i, (l0, l1, recs) in enumerate(M['s9']):
            a = O.put(l0, 2) if l0 else 0; bb = O.put(l1, 2) if l1 else 0; c = O.put(enc_tlvs(recs), 2) if recs else 0
            struct.pack_into('<6H', O.b, o9 + 12 * i, a, len(l0) // 2, bb, len(l1) // 2, c, len(recs))
    if 3 in bits: ent23[3] = O.reserve(24 * cnt(3)); tab[3] = (ent23[3], cnt(3))
    for x, base in ent23.items(): fill23(x, base)
    for x in bits:
        if x not in tab: tab[x] = (0, cnt(x))
    for i, x in enumerate(bits):
        o, n = tab[x]; struct.pack_into('<HH', O.b, toff + 4 * i, o if n else 0, n)
    used = len(O.b)
    struct.pack_into('<4Hii', O.b, 0, used, h['w1'], h['w2'], h['magic'], h['lon'], h['lat'])
    struct.pack_into('<BBHHHH', O.b, 0x10, h['shift'], hk, h['hoff'], h['hk2'], mask, toff)
    if size is None: size = (used + 0xfff) & ~0xfff
    if used > size: raise ValueError(f'block needs {used:#x} bytes > {size:#x}')
    return bytes(O.b) + bytes(size - used)


def patch_list4(b, old, new):
    """The block bytes b (parsed as old) with the list-4 entries of new written in place, when new differs from old
    only in the values of list-4 entries (same counts) and no changed list shares its bytes with another list.
    Our encoder lays some blocks out differently from the card (a few bytes larger), so blocks around a
    regenerated area, where only entries are renumbered, are better patched than encoded. None if not possible."""
    if {k: v for k, v in old.items() if k != 's5'} != {k: v for k, v in new.items() if k != 's5'} or len(old['s5']) != len(new['s5']):
        return None
    b = bytearray(b)
    mask = old['hdr']['mask']; toff = struct.unpack_from('<H', b, 0x18)[0]
    bits = [x for x in range(16) if mask >> x & 1]
    o5 = struct.unpack_from('<H', b, toff + 4 * bits.index(5))[0]
    where = {}; used = {}
    for i, (lo_, ln_) in enumerate(zip(old['s5'], new['s5'])):
        if lo_[:5] != ln_[:5] or {x: v for x, v in lo_[5].items() if x != 4} != {x: v for x, v in ln_[5].items() if x != 4}: return None
        m, off = struct.unpack_from('<HH', b, o5 + 12 * i + 8)
        p = off
        for bit in range(16):
            if m >> bit & 1:
                lo, lc = struct.unpack_from('<HH', b, p); p += 4
                if bit:
                    used.setdefault((lo, LIST_SZ[bit] * lc), []).append(i)
                    if bit == 4: where[i] = (lo, lc)
    for i, (lo_, ln_) in enumerate(zip(old['s5'], new['s5'])):
        a, c = lo_[5].get(4, b''), ln_[5].get(4, b'')
        if a == c: continue
        if len(a) != len(c) or i not in where: return None
        lo, lc = where[i]
        if len(used[(lo, 4 * lc)]) > 1 or any(r != (lo, 4 * lc) and r[0] < lo + 4 * lc and lo < r[0] + r[1] for r in used): return None
        b[lo:lo + 4 * lc] = c
    return bytes(b)


def counts8(M):
    """The counts of section 0 record type 8 for the links and nodes of model M: (nodes, own links, shape points,
    kind 6/7 links, 0). Checked against all 352 road blocks of the three Tortosa files:
      [1] links of kind 0 (f0 >> 13; they come first, numbered 1..n);
      [2] shape points: list 1 entries (2 bytes) + list 5 entries (4 bytes) over all links;
      [3] links of kind 6 or 7.
    The positioning map library sizes its copy of the cluster from [1]-[3] (ldb_u32GetClusterSize 0x56b458: one
    0x24-byte record per own link), so a block with more links than the record says is read past its end.
    [0] is not read there; it is the number of leading nodes whose arms all lie on links of kind 0 or 7 (exact on
    287 of the 352 blocks, close on the others)."""
    s5 = M['s5']; kind = [e[0] >> 13 for e in s5]

    def ok(a): return 0 < (a & 0x3ff) <= len(s5) and kind[(a & 0x3ff) - 1] in (0, 7)
    n0 = 0
    for e in M['s4']:
        if not all(ok(a) for a in (e[4] or [])): break
        n0 += 1
    n1 = next((i for i, k in enumerate(kind) if k != 0), len(kind))
    pts = sum(len(e[5].get(1, b'')) // 2 + len(e[5].get(5, b'')) // 4 for e in s5)
    return n0, n1, pts, sum(1 for k in kind if k in (6, 7)), 0


def set_counts8(M):
    """Rewrite section 0 record type 8 of model M from its links and nodes (counts8), keeping its length."""
    s0 = M.get('s0')
    if not s0: return
    for i, (ty, pay) in enumerate(s0):
        if ty == 8 and len(pay) >= 8:
            v = counts8(M); n = len(pay) // 2
            s0[i] = (ty, struct.pack('<%dH' % n, *(list(v) + [0] * n)[:n]) + pay[2 * n:])
