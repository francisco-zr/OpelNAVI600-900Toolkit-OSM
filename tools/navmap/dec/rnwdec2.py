"""Experimental generic decoder for navNNNNN.dat blocks: header mask -> sections."""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct, os, json, collections, sys
D = navpaths.RNW
K = 360 / 2**32
def is_block(d, P):
    return P + 0x40 <= len(d) and struct.unpack_from('<H', d, P + 6)[0] == 0xb800 and struct.unpack_from('<H', d, P + 0x12)[0] == 0x1a
def header(d, P):
    bid, w1, seq, magic, lon, lat = struct.unpack_from('<4Hii', d, P)
    shift, hk, hoff, hk2, mask, toff = struct.unpack_from('<BBHHHH', d, P + 0x10)
    bits = [b for b in range(16) if mask >> b & 1]
    secs = {b: struct.unpack_from('<HH', d, P + toff + 4 * i) for i, b in enumerate(bits)}
    return dict(P=P, bid=bid, w1=w1, seq=seq, lon=lon, lat=lat, shift=shift, hk=hk, mask=mask, toff=toff, secs=secs)
def nodes(d, h):
    o, n = h['secs'].get(8, (0, 0)); P, s = h['P'], h['shift']
    return [((h['lon'] + (a << s)) * K, (h['lat'] + (c << s)) * K) for a, c in (struct.unpack_from('<hh', d, P + o + 4 * k) for k in range(n))]
def links(d, h):
    o, n = h['secs'].get(5, (0, 0)); P, s = h['P'], h['shift']; out = []
    for i in range(n):
        f0, f1, f2, f3, mask, off = struct.unpack_from('<6H', d, P + o + 12 * i)
        p = P + off; lists = {}
        for bit in range(16):
            if mask >> bit & 1: lists[bit] = struct.unpack_from('<HH', d, p); p += 4
        shape = []
        if 5 in lists:
            so, sc = lists[5]
            shape = [((h['lon'] + (a << s)) * K, (h['lat'] + (c << s)) * K) for a, c in (struct.unpack_from('<hh', d, P + so + 4 * k) for k in range(sc))]
        out.append(dict(f=[f0, f1, f2, f3], mask=mask, lists=lists, shape=shape))
    return out
def blocks_of(d):
    """headers of the blocks of a tile file's bytes, found by their page (a generated file may hold blocks at
    other pages than the card, see gen/relink.py)"""
    return [header(d, P) for P in range(0x1000, len(d), 0x1000) if is_block(d, P)]
def all_blocks(f):
    d = open(os.path.join(D, f), 'rb').read()
    return d, [header(d, P) for P in range(0x1000, len(d), 0x1000) if is_block(d, P)]
if __name__ == '__main__':
    masks = collections.Counter(); n = 0
    for f in sorted(os.listdir(D)):
        if not f.startswith('nav') or f == 'nav_root.dat': continue
        d, hs = all_blocks(f)
        for h in hs: masks[(hex(h['mask']), h['hk'], h['toff'], h['w1'] & 0xf9)] += 1; n += 1
    print('blocks', n); [print(' ', k, v) for k, v in masks.most_common(25)]
