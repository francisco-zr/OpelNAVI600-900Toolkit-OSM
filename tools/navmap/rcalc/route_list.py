"""The radio's route list (state 9 of the route process), as element bytes read from the emulator.

Element layout (0x74 bytes): see tools/docs/procnav_emu_README.md. Pure Python: no emulator needed."""
import struct


def route_chain(elems, summary=None):
    """Elements of the chosen route, in driving order.

    The route list is a linked list: u32 `+0x10` of an element is the index, counted from 1, of the next element
    (`0x10000` or 0 on the last one). With one start entry point the list is stored in order. With several (both
    directions of the start link) it holds one route per entry point, sharing their common tail; the route from the
    car's own direction can be "drive the start link, turn round, then the best route". The summary (`elem_length`,
    `resistance`) describes the best route: the chain starts at the element whose remaining distance (`+0x2c`) and
    time (`+0x30`) equal it. Without a summary match, the head with the lowest time."""
    n = len(elems)
    if not n: return []
    nxt = [struct.unpack_from('<I', e, 0x10)[0] for e in elems]
    rest = lambda i: struct.unpack_from('<II', elems[i], 0x2c)
    want = summary and (summary.get('elem_length'), summary.get('resistance'))
    if all(nxt[i] == i + 2 for i in range(n - 1)) and (not want or rest(0) == want): return list(elems)
    refd = {x - 1 for x in nxt if 1 <= x <= n}
    heads = [i for i in range(n) if i not in refd] or [0]
    match = [i for i in range(n) if want and rest(i) == want]
    head = min(match, key=lambda i: (i not in heads, i)) if match else min(heads, key=lambda i: rest(i)[1])
    out, seen, i = [], set(), head
    while 0 <= i < n and i not in seen:
        seen.add(i); out.append(elems[i]); i = nxt[i] - 1
    return out
