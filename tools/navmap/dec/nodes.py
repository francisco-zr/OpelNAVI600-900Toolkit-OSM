import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct, os, json
D = navpaths.RNW
K = 360 / 2**32
def blocks(f):
    d = open(os.path.join(D, f), 'rb').read()
    tid, size, a, b, start, count = struct.unpack_from('<IIHHHH', d, 0)
    out = []
    for i in range(count):
        fl, sid, lon, lat, *_ = struct.unpack_from('<IIiiBBHI', d, start + 24 * i)
        for P in range(0x4000, len(d), 0x1000):
            if struct.unpack_from('<HHHH', d, P)[3] == 0xb800 and d[P+8:P+16] == struct.pack('<ii', lon, lat) and struct.unpack_from('<H', d, P)[0] == sid & 0xffff:
                secs = [struct.unpack_from('<HH', d, P + 0x2e + 4 * k) for k in range(8)]
                out.append(dict(file=f, sid=sid, P=P, lon=lon, lat=lat, secs=secs, d=d))
                break
    return out
if __name__ == '__main__':
    res = []
    for f in ('nav29367.dat', 'nav29317.dat', 'nav29090.dat'):
        for b in blocks(f):
            o, n = b['secs'][6]
            pts = [struct.unpack_from('<hh', b['d'], b['P'] + o + 4 * i) for i in range(n)]
            res.append(dict(file=f, sid=b['sid'], lon=b['lon'] * K, lat=b['lat'] * K, pts=pts))
            xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
            print(f"{f} {b['sid']:#x} ref ({b['lat']*K:.4f},{b['lon']*K:.4f}) nodes {n} dx[{min(xs)},{max(xs)}] dy[{min(ys)},{max(ys)}]")
    json.dump(res, open('/tmp/claude-1000/s/906996230116/scratchpad/nodes.json', 'w'))
