"""Tests for tools/navmap/rcalc/route_list.py.  Run: python3 -m unittest discover -s tools/tests"""
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap' / 'rcalc'))

from route_list import route_chain  # noqa: E402


def elem(link, nxt, dist, time):
    """a 0x74-byte route element with only the fields route_chain reads"""
    e = bytearray(0x74)
    struct.pack_into('<H', e, 0, link)
    struct.pack_into('<I', e, 4, 5)
    struct.pack_into('<I', e, 0x10, nxt)
    struct.pack_into('<II', e, 0x2c, dist, time)
    return bytes(e)


def links(es):
    return [struct.unpack_from('<H', e)[0] for e in es]


class RouteChain(unittest.TestCase):
    def test_linear_list_kept(self):
        es = [elem(1, 2, 30, 20), elem(2, 3, 20, 12), elem(3, 0x10000, 5, 3)]
        self.assertEqual(route_chain(es), es)
        self.assertEqual(route_chain(es, dict(elem_length=30, resistance=20)), es)

    def test_two_starts_share_tail(self):
        # one route per start direction: 0 -> 1 -> 3 (time 50) and 2 -> 3 (time 45); both end in element 3
        es = [elem(10, 2, 60, 50), elem(11, 4, 40, 30),
              elem(0x800a, 4, 70, 45), elem(12, 0x10000, 20, 10)]
        self.assertEqual(links(route_chain(es, dict(elem_length=70, resistance=45))), [0x800a, 12])
        self.assertEqual(links(route_chain(es, dict(elem_length=60, resistance=50))), [10, 11, 12])
        self.assertEqual(links(route_chain(es)), [0x800a, 12])      # no summary: lowest head time

    def test_turn_round_prefix_dropped(self):
        # stored in order, but the first element drives the start link the car's way before turning round;
        # the summary starts at the second element
        es = [elem(7, 2, 80, 200), elem(0x8007, 3, 66, 90), elem(8, 0x10000, 10, 5)]
        self.assertEqual(links(route_chain(es, dict(elem_length=66, resistance=90))), [0x8007, 8])

    def test_prefix_appended_at_end(self):
        # the car's-direction start stored last, pointing at the head of the best route
        es = [elem(1, 2, 50, 40), elem(2, 0x10000, 10, 6), elem(0x8001, 1, 64, 160)]
        self.assertEqual(links(route_chain(es, dict(elem_length=50, resistance=40))), [1, 2])
        self.assertEqual(links(route_chain(es, dict(elem_length=64, resistance=160))), [0x8001, 1, 2])

    def test_empty(self):
        self.assertEqual(route_chain([]), [])


if __name__ == '__main__':
    unittest.main()
