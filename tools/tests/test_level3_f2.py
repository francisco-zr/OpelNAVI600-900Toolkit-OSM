"""Synthetic test of level-3 f2 in-place patching: only f2 words of level-3 kind-0 links change, block sizes
stay identical, member f2 are read from the rebuilt l2blocks when given, and no card data is needed
(OPELNAVI_PRISTINE_IBE pointed at a non-existent dir so there are no native exceptions)."""
import os, struct, sys, tempfile, unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'navmap'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'navmap', 'gen'))
import navpaths  # noqa: F401
import level2


def raw_block(f0s, f2s, lists):
    n = len(f0s)
    out = bytearray(1024)
    struct.pack_into('<H', out, 0x16, 1 << 5); struct.pack_into('<H', out, 0x18, 32)
    struct.pack_into('<HH', out, 32, 64, n)          # section table: section 5 at 64, n records
    cur = 64 + 12 * n
    for i in range(n):
        L = lists[i]; hp = cur; cur += 4 * len(L)
        for bit in sorted(L):
            data = L[bit]
            out[cur:cur + len(data)] = data
            out[hp:hp + 4] = struct.pack('<HH', cur, len(data) // 4); hp += 4; cur += len(data)
        struct.pack_into('<6H', out, 64 + 12 * i, f0s[i], 0, f2s[i], 0, sum(1 << b for b in L), hp - 4 * len(L))
    used = max(512, (cur + 15) // 16 * 16)
    struct.pack_into('<H', out, 0, used)
    return bytes(out[:used])


class FakeCard:
    def __init__(self):
        l3_lists = [{3: struct.pack('<HHHH', 1, 1, 2, 1)}, {3: struct.pack('<HH', 1, 1)}]
        b3 = raw_block([0x0, 0x2800], [111, 555], l3_lists)
        b2 = raw_block([0x0, 0x0], [10, 20], [{}, {}])
        self.raw = bytearray(0x3000)
        self.raw[0x1000:0x1000 + len(b3)] = b3
        self.raw[0x2000:0x2000 + len(b2)] = b2
        self.hdrs = {
            0x1000: {'P': 0x1000, 'lon': 111, 'lat': 222, 'secs': {5: (64, 2), 2: (800, 1)}},
            0x2000: {'P': 0x2000, 'lon': 333, 'lat': 444, 'secs': {5: (64, 2), 2: (800, 1)}},
        }
        # L3 block 0x1000 has child (0x2000, also in nav00001.dat) -> identified as a level-3 block.
        # 0x2000 has child ('nav29000.dat', ...) -> level-2 block, not level 3.
        self.models = {
            (level2.L2FILE, 0x1000): {
                's5': [(0x0, 0, 111, 0, 8, {3: struct.pack('<HHHH', 1, 1, 2, 1)}),
                       (0x2800, 0, 555, 0, 8, {3: struct.pack('<HH', 1, 1)})],
                's2': [(b'LLLKEY12', b'\0\0', None)], 's3': []},
            (level2.L2FILE, 0x2000): {
                's5': [(0x0, 0, 10, 0, 0, {}), (0x0, 0, 20, 0, 0, {})],
                's2': [(b'MAINKEY1', b'\0\0', None)], 's3': []},
        }
        self.keymap = {b'LLLKEY12': (level2.L2FILE, 0x2000), b'MAINKEY1': ('nav29000.dat', 0x50000)}

    def file(self, f):
        assert f == level2.L2FILE
        return bytes(self.raw), self.hdrs, {P: 0x1000 for P in self.hdrs}

    def model(self, f, P):
        return self.models[(f, P)]

    def key_block(self, k8):
        return self.keymap.get(bytes(k8))


class Level3F2Test(unittest.TestCase):
    def test_patches_only_f2_of_kind0_l3_links_from_l2blocks(self):
        fc = FakeCard()
        with tempfile.TemporaryDirectory() as td:
            old = os.environ.get('OPELNAVI_PRISTINE_IBE')
            os.environ['OPELNAVI_PRISTINE_IBE'] = os.path.join(td, 'nonexistent')
            level2._L3_NATIVE_ANOM.clear()
            try:
                stats = {}
                l2new = {'s5': [(0x0, 0, 300, 0, 0, {}), (0x0, 0, 400, 0, 0, {})], 's2': [], 's3': []}
                patches = level2.l3_f2_block_patches(fc, {(level2.L2FILE, 0x2000): l2new}, stats)
            finally:
                if old is None: os.environ.pop('OPELNAVI_PRISTINE_IBE', None)
                else: os.environ['OPELNAVI_PRISTINE_IBE'] = old
        self.assertEqual(list(patches.keys()), [0x1000])
        b = patches[0x1000]
        # s5 at offset 64: link 1 f2 at 64+4=68, link 2 f2 at 64+12+4=80
        self.assertEqual(struct.unpack_from('<H', b, 68)[0], 700)    # 300 + 400 from l2blocks override
        self.assertEqual(struct.unpack_from('<H', b, 80)[0], 555)    # kind 5 external untouched
        w0 = struct.unpack_from('<H', fc.raw, 0x1000)[0]
        orig = bytes(fc.raw[0x1000:0x1000 + w0])
        self.assertEqual(len(b), len(orig))
        diffs = [q for q in range(len(b)) if b[q] != orig[q]]
        self.assertTrue(diffs and all(q in (68, 69) for q in diffs), diffs)


if __name__ == '__main__':
    unittest.main()
