import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct
def node_extra(d, P, o, c):
    """Parse c records of (u16 size, u16 type, payload) starting at block offset o."""
    out = []; p = P + o
    for _ in range(c):
        size, typ = struct.unpack_from('<HH', d, p)
        out.append((typ, d[p + 4:p + size])); p += size + (size & 1)
    return out
def turn_matrix(payload):
    n = struct.unpack_from('<H', payload)[0]
    return [list(payload[2 + i * n:2 + (i + 1) * n]) for i in range(n)]
