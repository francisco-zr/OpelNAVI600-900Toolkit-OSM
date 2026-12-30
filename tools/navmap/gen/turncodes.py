"""Turn codes: node record type 0x01, the manoeuvre the guidance gives for each pair of arms.

Payload: u16 n (arms), then n x n u16 cells, in-arm major. With bit 15 set, a cell is an index into the global
manoeuvre table (97 words, the same in every converted block; converter pair 6). Without it, the cell is an index
into the block's own table, built from section 6. `0x181ce8` reads the word list behind a cell.

The radio needs these codes to finish a route. In state 9, `0x2a70f4` reads the list for each manoeuvre item and
sets "destination reached" (bit 3 at +0x48) only after a word with bit 13 (a real manoeuvre). On blocks without
turn codes and without complex junctions (section 7), long routes end 9 -> 7 instead of 9 -> 9.

We do not know the meaning of every bit of the words. The cells are predicted from what the card uses at similar
junctions: turn angle (45 degree sectors, U-turn apart), number of arms, class and urban flag of the two links.
The model is learnt from the card's own blocks when the generator runs, so no card data is stored here.
"""
import math, struct, collections
import fringe

SECTOR = 45


def heading(a, b):
    k = math.cos(math.radians((a[1] + b[1]) / 2))
    return math.degrees(math.atan2((b[0] - a[0]) * k, b[1] - a[1])) % 360      # 0 = north, 90 = east


def turn(head_in, head_out):
    """head_in = heading leaving the node along the arm we arrive on; signed turn in degrees, + = right"""
    return (head_out - (head_in + 180) + 540) % 360 - 180


def features(i, j, heads, attrs):
    """heads[k] = heading leaving the node along arm k; attrs[k] = (f0, f1) of its link, or None"""
    if i == j: sec = 'U'
    elif heads[i] is None or heads[j] is None: sec = None
    else: sec = int((turn(heads[i], heads[j]) + 180 + SECTOR / 2) // SECTOR) % (360 // SECTOR)
    a, b = attrs[i], attrs[j]
    return (sec, min(len(heads), 5), a and a[0] & 7, b and b[0] & 7, a and a[1] >> 6 & 1, b and b[1] >> 6 & 1)


LEVELS = 6          # the key is cut from the end: drop urban flags, then classes, then arm count


class Model:
    def __init__(s):
        s.tab = [collections.defaultdict(collections.Counter) for _ in range(LEVELS)]
        s.n = 0

    def add(s, f, cell):
        s.n += 1
        for l in range(LEVELS):
            k = f[:len(f) - l]
            if None not in k: s.tab[l][k][cell] += 1

    def predict(s, f):
        for l in range(LEVELS):
            k = f[:len(f) - l]
            if None in k: continue
            c = s.tab[l].get(k)
            if c: return c.most_common(1)[0][0]
        return None

    def record(s, heads, attrs):
        """payload of a type 0x01 record, or None when the model has nothing to say"""
        n = len(heads); cells = []
        for i in range(n):
            for j in range(n):
                v = s.predict(features(i, j, heads, attrs))
                if v is None: return None
                cells.append(v)
        return struct.pack(f'<H{n * n}H', n, *cells)


def arm_heads(M, ni, lk):
    """headings and (f0, f1) of the arms of node ni of a parsed card block; None for arms we cannot place"""
    heads, attrs = [], []
    npos = fringe.node_pos(M, ni)
    for r in lk:
        k = r & 0x3ff
        if r & 0xc00 or not 0 < k <= len(M['s5']):
            heads.append(None); attrs.append(None); continue
        f0, f1 = M['s5'][k - 1][0], M['s5'][k - 1][1]
        ln = fringe.link_nodes(M, k)
        a = [i for i, fl in ln if not fl & 0x8000]; b = [i for i, fl in ln if fl & 0x8000]
        if not a or not b:
            heads.append(None); attrs.append((f0, f1)); continue
        pa = fringe.node_pos(M, a[0])
        pts = [pa] + fringe.shape_pts(M, k, pa) + [fringe.node_pos(M, b[0])]
        if r & 0x8000: pts = pts[::-1]
        q = next((x for x in pts[1:] if abs(x[0] - npos[0]) + abs(x[1] - npos[1]) > 1e-5), pts[-1])
        heads.append(heading(npos, q)); attrs.append((f0, f1))
    return heads, attrs


def learn(models):
    """models = parsed card blocks; learns from their type 0x01 cells that use the global table"""
    m = Model()
    for M in models:
        for ni, (b0, b1, nn, ex, lk) in enumerate(M.get('s4', [])):
            if not ex or not lk: continue
            recs = [p for rl in ex for t, p in rl if t == 1]
            if not recs: continue
            p = recs[0]; n = struct.unpack_from('<H', p)[0]
            if n != len(lk): continue
            cells = struct.unpack_from(f'<{n * n}H', p, 2)
            heads, attrs = arm_heads(M, ni, lk)
            for i in range(n):
                for j in range(n):
                    if cells[i * n + j] & 0x8000: m.add(features(i, j, heads, attrs), cells[i * n + j])
    return m
