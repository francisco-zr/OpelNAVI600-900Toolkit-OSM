"""relink.py on synthetic tile files: blocks keep their pages when they fit, move to the end of the file when
not, and every aligned key that names them is rewritten (tile files and .tci), nothing else."""
import os, sys, struct, tempfile, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'navmap', 'gen'))
import relink

PAGE = 0x1000
TILE_A, TILE_B = 0x11110000, 0x22220000


def block(used, fill=0):
    """a minimal block: used size, kind, seq, 0xb800 marker, word 0x1a at 0x12, padded to its pages"""
    b = bytearray(used)
    struct.pack_into('<HHHH', b, 0, used, 0, 1, 0xb800)
    struct.pack_into('<H', b, 0x12, 0x1a)
    for i in range(0x40, used): b[i] = fill
    return b


def key(page, tile, used, low=0x409):
    return struct.pack('<II', page | low, tile | used)


def tile_file(tile, blocks, refs=()):
    """header: tile id, file size; blocks at the given pages; refs = (offset, 8-byte key) written in the header page"""
    end = max(P + len(relink.pad(b)) for P, b in blocks.items())
    d = bytearray(end)
    struct.pack_into('<II', d, 0, tile | 0x100, end)
    for P, b in blocks.items(): d[P:P + len(b)] = b
    for off, k in refs: d[off:off + 8] = k
    return d


class RelinkTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory(); r = self.rnw = os.path.join(self.dir.name, 'rnw')
        os.makedirs(r); self.map = os.path.join(self.dir.name, 'map'); os.makedirs(self.map)
        # A: blocks at 0x1000 (0x800 used, one page) and 0x2000 (0x900 used); B cites both, A's header cites B's block
        self.kA1, self.kA2 = key(0x1000, TILE_A, 0x800), key(0x2000, TILE_A, 0x900)
        self.kB = key(0x1000, TILE_B, 0x700, low=0x9)
        a = tile_file(TILE_A, {0x1000: block(0x800), 0x2000: block(0x900)}, [(0x20, self.kB), (0x28, self.kA1)])
        b = tile_file(TILE_B, {0x1000: block(0x700)}, [(0x20, self.kA1), (0x30, self.kA2), (0x41, self.kA1)])
        open(os.path.join(r, 'nav00010.dat'), 'wb').write(a); open(os.path.join(r, 'nav00020.dat'), 'wb').write(b)
        open(os.path.join(self.map, 'X.tci'), 'wb').write(b'\0' * 8 + self.kA1 + self.kA2 + self.kB)

    def tearDown(self):
        self.dir.cleanup()

    def test_in_place_resize(self):
        files, tci, moves, keys = relink.relink({('nav00010.dat', 0x1000): bytes(block(0xc00))}, self.rnw, self.map, log=lambda *a: None)
        self.assertEqual(moves, {})
        new = key(0x1000, TILE_A, 0xc00)
        self.assertEqual(keys[('nav00010.dat', 0x1000)], (self.kA1, new))
        a, b = files['nav00010.dat'], files['nav00020.dat']
        self.assertEqual(a[0x28:0x30], new); self.assertEqual(b[0x20:0x28], new)
        self.assertEqual(b[0x41:0x49], self.kA1, 'unaligned bytes are not a reference')
        self.assertEqual(b[0x30:0x38], self.kA2, 'other keys stay')
        self.assertEqual(struct.unpack_from('<H', a, 0x1000)[0], 0xc00)
        self.assertEqual(tci['X.tci'][8:16], new)

    def test_move_to_end(self):
        files, tci, moves, keys = relink.relink({('nav00010.dat', 0x1000): bytes(block(0x1800, fill=7))}, self.rnw, self.map, log=lambda *a: None)
        a = files['nav00010.dat']
        self.assertEqual(moves, {('nav00010.dat', 0x1000): 0x3000})
        self.assertEqual(struct.unpack_from('<I', a, 4)[0], len(a)); self.assertEqual(len(a), 0x5000)
        self.assertEqual(a[0x1000:0x2000], bytes(PAGE), 'old pages are cleared')
        self.assertEqual(a[0x2000:0x2900], bytes(block(0x900)), 'the next block stays')
        new = key(0x3000, TILE_A, 0x1800)
        self.assertEqual(files['nav00020.dat'][0x20:0x28], new); self.assertEqual(a[0x28:0x30], new)
        self.assertEqual(tci['X.tci'][8:16], new)

    def test_low_bits_kept(self):
        files, tci, moves, keys = relink.relink({('nav00020.dat', 0x1000): bytes(block(0x600))}, self.rnw, self.map, log=lambda *a: None)
        self.assertEqual(files['nav00010.dat'][0x20:0x28], key(0x1000, TILE_B, 0x600, low=0x9))
        self.assertEqual(tci['X.tci'][24:32], key(0x1000, TILE_B, 0x600, low=0x9))

    def test_same_size_changes_no_key(self):
        files, tci, moves, keys = relink.relink({('nav00010.dat', 0x2000): bytes(block(0x900, fill=1))}, self.rnw, self.map, log=lambda *a: None)
        self.assertEqual(keys, {}); self.assertEqual(tci, {}); self.assertEqual(list(files), ['nav00010.dat'])


if __name__ == '__main__':
    unittest.main()
