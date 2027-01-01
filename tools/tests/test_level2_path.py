"""Tests for level2.Detail.path (level-2 course search) in tools/navmap/gen/level2.py.
Run: python3 -m unittest discover -s tools/tests"""
import collections
import importlib.util
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap'))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap' / 'gen'))

import level2  # noqa: E402

# A square A-B-C-D, about 110 m a side, plus a diagonal A-C; points are (lon, lat) near 0,40.
POS = {'A': (0.0, 40.0), 'B': (0.0013, 40.0), 'C': (0.0013, 40.001), 'D': (0.0, 40.001)}


def net(diag_f1=0, ab_f1=0, diag_f0=0):
    """links 0: A-B, 1: B-C, 2: A-D, 3: D-C, 4: A-C (the diagonal, shortest)"""
    ends = [('A', 'B', ab_f1, 0), ('B', 'C', 0, 0), ('A', 'D', 0, 0), ('D', 'C', 0, 0), ('A', 'C', diag_f1, diag_f0)]
    links = []
    for i, (a, b, f1, f0) in enumerate(ends):
        pa, pb = POS[a], POS[b]
        links.append(dict(id=i, a=a, b=b, f0=f0, f1=f1, pts=[pa, pb], len=level2.metres(pa, pb)))
    by_node = collections.defaultdict(list)
    for l in links:
        by_node[l['a']].append((l['id'], 0)); by_node[l['b']].append((l['id'], 1))
    d = level2.Detail(links, by_node, POS)
    d.jumps = lambda n: []          # no kept-link jumps in this network
    return d


GUIDE = [POS['A'], POS['C']]


@unittest.skipUnless(importlib.util.find_spec('numpy'), 'numpy is needed (fringe.poly_dist_many)')
class DetailPath(unittest.TestCase):
    def path(self, d, **kw):
        p = d.path({'A': 0.0}, {'C': 0.0}, GUIDE, maxdev=5000.0, **kw)
        return [i for i, rev in p] if p is not None else None

    def test_shortest(self):
        self.assertEqual(self.path(net()), [4])

    def test_banned_link_is_avoided(self):
        self.assertIn(self.path(net(), banned=frozenset({4})), ([0, 1], [2, 3]))

    def test_no_service_roads(self):
        # a service road (f1 bit 10) is never part of a course, however short
        self.assertIn(self.path(net(diag_f1=0x400)), ([0, 1], [2, 3]))

    def test_one_way(self):
        # diagonal one-way C -> A only (0x20: backward only): the course A -> C goes round
        self.assertIn(self.path(net(diag_f1=0x20)), ([0, 1], [2, 3]))
        # and A-B one-way backward too: only A-D-C is left
        self.assertEqual(self.path(net(diag_f1=0x20, ab_f1=0x20)), [2, 3])

    def test_no_tracks(self):
        # a track (class 6/7, f0 & 7 >= 6) is never part of a level-2 course, however short
        self.assertIn(self.path(net(diag_f0=0x76)), ([0, 1], [2, 3]))

    def test_no_way(self):
        d = net(diag_f1=0x400)
        self.assertIsNone(self.path(d, banned=frozenset({0, 2})))


if __name__ == '__main__':
    unittest.main()
