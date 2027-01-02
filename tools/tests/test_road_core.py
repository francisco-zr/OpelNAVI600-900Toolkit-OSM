"""Unit test for road_core_to_seeds (sea islands separated by ferry only vs mainland pockets)."""
import os, sys, unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'navmap'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'navmap', 'gen'))
import navpaths  # noqa: F401
import gen_region as gr


def make_drive(links):
    def d(i, e):
        f1 = links[i]['f1']
        return not f1 & 0x800 and not f1 & (0x20 if e == 0 else 0x10)
    return d


class RoadCoreTest(unittest.TestCase):
    def test_island_ferry_excluded_local_street_pocket_kept(self):
        # nodes: 0 = seed ('OUT' outer border), 1..3 mainland roads; 4 connected by a two-way residential street
        # to 2 (mainland street-connected pocket -> in core); 5..7 island with its own roads, linked to mainland
        # only by a ferry link (must stay off road core); 8 linked by one-way street 1 -> 8 only (cannot return -> off core).
        specs = [
            (0, 1, 0, 'primary'), (1, 2, 0, 'primary'), (2, 3, 0, 'primary'),
            (2, 4, 0, 'residential'),
            (5, 6, 0, 'tertiary'), (6, 7, 0, 'tertiary'), (7, 5, 0, 'tertiary'),
            (3, 5, 0, 'ferry'),
            (1, 8, 0x10, 'residential'),
        ]
        links = [{'id': i, 'a': a, 'b': b, 'f1': f1, 'tags': {'highway': hw}} for i, (a, b, f1, hw) in enumerate(specs)]
        by_node = {}
        for l in links:
            by_node.setdefault(l['a'], []).append((l['id'], 0)); by_node.setdefault(l['b'], []).append((l['id'], 1))
        core = gr.road_core_to_seeds(links, by_node, make_drive(links), {0})
        self.assertTrue({0, 1, 2, 3, 4} <= core)
        self.assertFalse({5, 6, 7} & core)
        self.assertNotIn(8, core)


if __name__ == '__main__':
    unittest.main()
