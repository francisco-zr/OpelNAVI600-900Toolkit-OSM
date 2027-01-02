"""Synthetic test for level-1 list 2 derived from level-2 list 3 (card rule verified on real card)."""
import os, struct, sys, unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'navmap'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'navmap', 'gen'))
import navpaths  # noqa: F401
import level2

class TestL1List2(unittest.TestCase):
    def build(self):
        # L2 block page 0x1000 has s2 children [m_main, m_other]; two L2 links:
        # k=1 owner (f0 kind 0) listing L1 k1=2 with t=0x8005 (rev) in child ci=1 -> val = 1 | 0x8000 = 0x8001
        # k=2 copy (f0 0x8000 = kind 4) listing L1 k1=3 in child ci=1 -> val = 2 | 0x400 = 0x402
        # and listing L1 k1=4 in child ci=2 (m_other) -> val = 2 | 0x400 = 0x402
        M2 = {
            's2': [(b'L2CHILD1', b'\0\0', None), (b'L2CHILD2', b'\0\0', None)],
            's3': [], 's5': [
                (0x0, 0, 100, 0, 0, {3: struct.pack('<HH', 0x8002, 1)}),
                (0x8000, 0, 200, 0, 0, {3: struct.pack('<HH', 3, 1) + struct.pack('<HH', 4, 2)}),
                (0xa000, 0, 0, 0, 0, {}),  # kind 5 external L2: ignored
            ]}
        l1s5 = [
            (0x0, 0, 10, 0, 0, {}),                                     # k1=1 kind0 not member -> untouched
            (0x0, 0, 20, 0, 0, {2: struct.pack('<H', 0x9999)}),           # k1=2 kind0 wrong l2 -> 0x8001
            (0x8000, 0, 30, 0, 0, {}),                                  # k1=3 kind4 missing list2 -> 0x402
        ]
        m_other_s5 = [(0x8000, 0, 40, 0, 0, {2: struct.pack('<H', 0x402)})]  # already exact -> not in output
        models = {
            ('nav00001.dat', 0x1000): M2,
            ('nav28000.dat', 0x10000): {'s5': l1s5, 's2': [], 's3': []},
            ('nav28000.dat', 0x20000): {'s5': m_other_s5, 's2': [], 's3': []},
        }
        keymap = {b'L2CHILD1': ('nav28000.dat', 0x10000), b'L2CHILD2': ('nav28000.dat', 0x20000)}
        return models, keymap

    def test_card_rule_values(self):
        models, keymap = self.build()
        l2models = {('nav00001.dat', 0x1000): models[('nav00001.dat', 0x1000)]}
        out = level2.l1_list2_from_l2(l2models, lambda m: models.get(m), keymap.get)
        m1 = ('nav28000.dat', 0x10000); m2 = ('nav28000.dat', 0x20000)
        self.assertEqual(out, {m1: {2: 0x8001, 3: 0x402}})
        # apply and re-run -> idempotent (0 further changes)
        for k1, val in out[m1].items():
            l = models[m1]['s5'][k1 - 1]
            L = dict(l[5]); L[2] = struct.pack('<H', val)
            models[m1]['s5'][k1 - 1] = (l[0], l[1], l[2], l[3], sum(1 << b for b in L), L)
        self.assertEqual(level2.l1_list2_from_l2(l2models, lambda m: models.get(m), keymap.get), {})


if __name__ == '__main__':
    unittest.main()
