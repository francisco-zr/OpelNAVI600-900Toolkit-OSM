"""Tests for counts8 / set_counts8 in tools/navmap/gen/blockmodel.py.  Run: python3 -m unittest discover -s tools/tests"""
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap'))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap' / 'gen'))

from blockmodel import counts8, set_counts8  # noqa: E402


def model():
    """links: 3 own (kind 0), a copy (kind 4), a kind-7 link; nodes: two on own links, one touching the copy"""
    s5 = [(0x11, 0, 10, 0x100, 0x22, {1: bytes(6), 5: bytes(8)}),     # 3 + 2 shape points
          (0x11, 0, 10, 0x100, 0x02, {1: bytes(4)}),                  # 2
          (0x11, 0, 10, 0x100, 0x00, {}),
          (0x8011, 0, 10, 0x100, 0x00, {}),                           # kind 4
          (0xe011, 0, 0, 0, 0x00, {})]                                # kind 7
    s4 = [(0, 2, 2, None, [1, 0x8005]),        # own + kind 7: counted
          (0, 2, 2, None, [0x8001, 2]),
          (0, 2, 2, None, [0x8002, 0x404]),    # touches the copy: the count stops here
          (0, 2, 2, None, [0x8003])]
    return dict(s0=[(29, b'\x70\x16'), (8, struct.pack('<5H', 9, 9, 9, 9, 0)), (69, bytes(6))], s4=s4, s5=s5)


class Counts8(unittest.TestCase):
    def test_counts(self):
        self.assertEqual(counts8(model()), (2, 3, 7, 1, 0))

    def test_set_keeps_other_records(self):
        M = model(); set_counts8(M)
        self.assertEqual(M['s0'][0], (29, b'\x70\x16'))
        self.assertEqual(M['s0'][1], (8, struct.pack('<5H', 2, 3, 7, 1, 0)))
        self.assertEqual(M['s0'][2], (69, bytes(6)))


if __name__ == '__main__':
    unittest.main()
