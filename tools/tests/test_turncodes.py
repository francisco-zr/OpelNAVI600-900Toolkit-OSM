import os, sys, struct, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'navmap'))
import navpaths  # noqa: F401  (adds gen/ to sys.path)
import turncodes


class TurnCodes(unittest.TestCase):
    def test_turn_sign(self):
        # arriving from the south (arm heading 180 = leaving southwards), leaving east: a right turn
        self.assertAlmostEqual(turncodes.turn(180, 90), 90)
        self.assertAlmostEqual(turncodes.turn(180, 270), -90)
        self.assertAlmostEqual(turncodes.turn(180, 0), 0)

    def test_predict_and_fallback(self):
        m = turncodes.Model()
        heads = [0.0, 90.0, 180.0]; attrs = [(5, 0), (5, 0), (3, 0x40)]
        m.add(turncodes.features(0, 1, heads, attrs), 0x8005)
        m.add(turncodes.features(0, 1, heads, attrs), 0x8005)
        m.add(turncodes.features(0, 1, heads, attrs), 0x8007)
        self.assertEqual(m.predict(turncodes.features(0, 1, heads, attrs)), 0x8005)
        # unknown classes: falls back to the angle sector and arm count
        self.assertEqual(m.predict(turncodes.features(0, 1, heads, [None, None, None])), 0x8005)

    def test_record_layout(self):
        m = turncodes.Model()
        heads = [0.0, 120.0, 240.0]; attrs = [(5, 0)] * 3
        for i in range(3):
            for j in range(3): m.add(turncodes.features(i, j, heads, attrs), 0x8000 | (i * 3 + j))
        p = m.record(heads, attrs)
        self.assertEqual(len(p) % 2, 0)
        n = struct.unpack_from('<H', p)[0]; cells = struct.unpack_from('<9H', p, 2)
        self.assertEqual(n, 3)
        self.assertEqual(cells[0], 0x8000)              # U-turn on arm 0
        self.assertEqual(cells[1], 0x8001)              # in-arm major

    def test_no_data(self):
        self.assertIsNone(turncodes.Model().record([0.0, 90.0, 180.0], [None] * 3))


if __name__ == '__main__':
    unittest.main()
