"""Tests for patch_list4 in tools/navmap/gen/blockmodel.py.  Run: python3 -m unittest discover -s tools/tests"""
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap'))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'navmap' / 'gen'))

from blockmodel import encode, parse, patch_list4  # noqa: E402


def block(ents1, ents2):
    """a small synthetic block: 2 nodes, 2 links (an owner and a copy), each with a list 4"""
    mask = (1 << 4) | (1 << 5) | (1 << 8)
    M = dict(hdr=dict(w1=1, w2=0, magic=0xb800, lon=1000, lat=2000, shift=7, hk2=0, hoff=0, hwords=bytes(8), mask=mask, w0=0),
             counts={4: 2, 5: 2, 8: 2},
             s4=[(0, 2, 2, None, [1, 2]), (0, 2, 2, None, [0x8001, 0x8002])],
             s5=[(0x11, 0, 10, 0x100, 0x10, {4: ents1}), (0x8011, 0, 10, 0, 0x10, {4: ents2})],
             s8=struct.pack('<hhhh', 0, 0, 10, 10))
    b = encode(M)
    return b, parse(b)


def with_list4(M, k, ents):
    N = dict(M); N['s5'] = list(M['s5'])
    l = N['s5'][k]; N['s5'][k] = l[:5] + ({4: ents},)
    return N


class PatchList4(unittest.TestCase):
    def test_renumbered_entry_is_written_in_place(self):
        b, M = block(struct.pack('<HH', 5, 1), struct.pack('<HH', 7, 1))
        N = with_list4(M, 1, struct.pack('<HH', 9, 1))
        out = patch_list4(b, M, N)
        self.assertEqual(len(out), len(b))
        self.assertEqual(parse(out)['s5'], N['s5'])

    def test_unchanged_block_is_returned_as_is(self):
        b, M = block(struct.pack('<HH', 5, 1), struct.pack('<HH', 7, 1))
        self.assertEqual(patch_list4(b, M, M), b)

    def test_more_entries_cannot_be_patched(self):
        b, M = block(struct.pack('<HH', 5, 1), struct.pack('<HH', 7, 1))
        self.assertIsNone(patch_list4(b, M, with_list4(M, 1, struct.pack('<HHHH', 9, 1, 3, 1))))

    def test_shared_list_bytes_are_not_patched(self):
        same = struct.pack('<HH', 5, 1)               # the encoder stores identical lists once
        b, M = block(same, same)
        self.assertIsNone(patch_list4(b, M, with_list4(M, 1, struct.pack('<HH', 9, 1))))

    def test_other_changes_cannot_be_patched(self):
        b, M = block(struct.pack('<HH', 5, 1), struct.pack('<HH', 7, 1))
        N = dict(M); N['s5'] = [M['s5'][0][:2] + (11,) + M['s5'][0][3:], M['s5'][1]]
        self.assertIsNone(patch_list4(b, M, N))


if __name__ == '__main__':
    unittest.main()
