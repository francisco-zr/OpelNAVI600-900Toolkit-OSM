"""Tests for merge_links in tools/navmap/gen/gen_region.py.  Run: python3 -m unittest discover -s tools/tests"""
import importlib.util
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap'))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap' / 'gen'))


def link(a, b, f1=0, name='A-1'):
    return dict(a=a, b=b, pts=[(a, 0.0), (b, 0.0)], len=10.0, f2=1, f0=0x22, f1=f1, blk=('x', 1), tags={'ref': name})


@unittest.skipUnless(importlib.util.find_spec('numpy'), 'gen_region needs numpy')
class MergeLinks(unittest.TestCase):
    def merge(self, links, keep=()):
        from gen_region import merge_links
        return merge_links(links, {}, set(keep), None)

    def test_chain_is_joined(self):
        out = self.merge([link(1, 2), link(2, 3), link(3, 4)])
        self.assertEqual(len(out), 1)
        self.assertEqual({out[0]['a'], out[0]['b']}, {1, 4})

    def test_three_links_at_a_node_after_an_earlier_merge(self):
        # A two-way road 1-2-3 splits at node 3 into a one-way stub 3->4 and a one-way piece 5->3 (the two
        # carriageways). The road's pieces are joined first (node 2); node 3 still has three links and must stay.
        # With a stale node list, node 3 saw only the stub and the other carriageway and joined them into one link
        # through the split, cutting the two-way road off (the A-397 south of Ronda).
        out = self.merge([link(1, 2), link(2, 3), link(3, 4, 0x10), link(5, 3, 0x10)])
        ends = sorted(tuple(sorted((l['a'], l['b']))) for l in out)
        self.assertEqual(ends, [(1, 3), (3, 4), (3, 5)])

    def test_keep_nodes(self):
        out = self.merge([link(1, 2), link(2, 3)], keep={2})
        self.assertEqual(len(out), 2)


if __name__ == '__main__':
    unittest.main()
