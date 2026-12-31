"""Frozen fringe: join regenerated blocks to the original blocks around them.

Original blocks outside the regenerated set ("outer" blocks) hold copies/externals whose list4 entries point to
links of the regenerated blocks by index. The radio gives every instance of one physical link the same identity
through these lists, so they must stay consistent. We keep, in each regenerated block, the original links that
take part in such instance groups (and their nodes) exactly as on the card, connect the OSM network to them, and
only renumber the entries in the outer blocks.
"""
import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
import struct, math, collections

LEN_UNIT = 256 * 40075016.7 / 2 ** 32
U = 2 ** 32 / 360.0


def entries(L):
    b = L.get(4, b'')
    return [struct.unpack_from('<HH', b, 4 * i) for i in range(len(b) // 4)]


def node_pos(M, i):
    h = M['hdr']; dx, dy = struct.unpack_from('<hh', M['s8'], 4 * i)
    return ((h['lon'] + (dx << h['shift'])) / U, (h['lat'] + (dy << h['shift'])) / U)


def link_nodes(M, k):
    """[(node index, ref flags)] of the nodes that reference link k (1-based)"""
    out = []
    for i, r in enumerate(M['s4']):
        for x in r[4] or []:
            if x & 0x3ff == k: out.append((i, x & 0xfc00))
    return out


def shape_pts(M, k, a_pos):
    """absolute points of a link's int8 shape (list1), starting at its start node"""
    sh = M['s5'][k - 1][5].get(1, b''); h = M['hdr']
    x, y = round(a_pos[0] * U) >> 8, round(a_pos[1] * U) >> 8; out = []
    for i in range(0, len(sh) - 1, 2):
        dx, dy = struct.unpack_from('<bb', sh, i); x += dx; y += dy; out.append(((x << 8) / U, (y << 8) / U))
    return out


def collect(card, R, extra=None):
    """R = set of regenerated detail blocks (file, page); extra = {Rb: link numbers} to keep as well.
    Returns dict(keep={Rb: {k_old: link info}}, nodes={(Rb, i_old): pos}, outer={Ob: model}, refs=[(Ob, link k, entry j, Rb, k_old)])"""
    nb = lambda M, i: card.key_block(M['s3'][i - 1][0][:8]) if 1 <= i <= len(M.get('s3', [])) else (None, None)
    outer = {}
    for b in R:
        for hd, tl, pay in card.model(*b).get('s3', []):
            ob = card.key_block(hd[:8])
            if ob[0] and ob not in R and ob not in outer:
                try: outer[ob] = card.model(*ob)
                except Exception: pass
    keep = collections.defaultdict(dict); refs = []
    for ob, M in outer.items():
        for k, l in enumerate(M.get('s5', []), 1):   # a block without links has no section 5
            for j, (t, ni) in enumerate(entries(l[5])):
                rb = nb(M, ni)
                if rb in R:
                    refs.append((ob, k, j, rb, t & 0x3ff)); keep[rb][t & 0x3ff] = None
    # the regenerated block's own instances that point outwards are kept as well
    for rb in R:
        M = card.model(*rb)
        for k, l in enumerate(M['s5'], 1):
            if any(nb(M, ni) in outer for t, ni in entries(l[5])): keep[rb][k] = None
    for rb, ks in (extra or {}).items():
        for k in ks: keep[rb].setdefault(k, None)
    nodes = {}
    for rb, ks in keep.items():
        M = card.model(*rb)
        for k in list(ks):
            l = M['s5'][k - 1]; ln = link_nodes(M, k)
            info = dict(kind=l[0] >> 13, f=l[:4], L={x: v for x, v in l[5].items() if x not in (2, 4)}, l2=l[5].get(2), ents=entries(l[5]), nodes=ln)
            for i, fl in ln: nodes[(rb, i)] = node_pos(M, i)
            if info['kind'] in (0, 4, 6):              # owners and copies hold both nodes
                a = [i for i, fl in ln if not fl & 0x8000]; b_ = [i for i, fl in ln if fl & 0x8000]
                if not a or not b_:
                    if info['kind'] == 0: info['kind'] = 'broken'
                    ks[k] = info; continue
                pa, pb = node_pos(M, a[0]), node_pos(M, b_[0])
                info['a'], info['b'] = a[0], b_[0]
                info['pts'] = [pa] + shape_pts(M, k, pa) + [pb]
            ks[k] = info
    return dict(keep=keep, nodes=nodes, outer=outer, refs=refs)


def seg_dist(p, a, b):
    k = math.cos(math.radians(p[1])) * 111319.5; K = 111319.5
    ax, ay, bx, by, px, py = a[0] * k, a[1] * K, b[0] * k, b[1] * K, p[0] * k, p[1] * K
    dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy
    t = 0 if L2 == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def poly_dist(p, pts):
    return min(seg_dist(p, a, b) for a, b in zip(pts, pts[1:])) if len(pts) > 1 else 1e9


def poly_dist_many(P, pts):
    """[poly_dist(p, pts) for p in P], with numpy (same formulas)"""
    import numpy as np
    if len(pts) < 2: return [1e9] * len(P)
    P = np.asarray(P, float); G = np.asarray(pts, float); K = 111319.5
    k = np.cos(np.radians(P[:, 1])) * K
    ax, ay = G[None, :-1, 0] * k[:, None], G[None, :-1, 1] * K; bx, by = G[None, 1:, 0] * k[:, None], G[None, 1:, 1] * K
    px, py = (P[:, 0] * k)[:, None], (P[:, 1] * K)[:, None]
    dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy
    t = np.where(L2 == 0, 0.0, np.clip(((px - ax) * dx + (py - ay) * dy) / np.where(L2 == 0, 1.0, L2), 0, 1))
    return np.hypot(px - ax - t * dx, py - ay - t * dy).min(1).tolist()
