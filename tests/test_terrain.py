import unittest

import numpy as np

from rm_nav.common import ASSETS
from rm_nav.terrain import Terrain, classify


class TerrainTests(unittest.TestCase):
    def test_regular_slope_and_steep_terrain(self):
        z = np.broadcast_to(np.arange(41)*.025, (41, 41)).copy()
        slope, _, blocked, _, label = classify(z, .08)
        self.assertAlmostEqual(slope[20, 20], 17.354, places=2)
        self.assertFalse(blocked[20, 20])
        self.assertGreater(label[20, 20], 0)
        slope, _, blocked, _, _ = classify(2*z, .08)
        self.assertGreater(slope[20, 20], 23.)
        self.assertTrue(blocked[20, 20])

    def test_drop_step_and_missing_support(self):
        z = np.zeros((51, 51))
        z[:, 25:] = -.18
        z[12:18, 12:18] = np.nan
        _, step, blocked, clear, label = classify(z, .08)
        self.assertAlmostEqual(step[30, 25], .18)
        self.assertTrue(blocked[30, 24] and blocked[30, 25])
        self.assertTrue(blocked[14, 14])
        self.assertLess(clear[14, 9], .32)
        self.assertNotEqual(label[30, 8], label[30, 42])

    @unittest.skipUnless((ASSETS / "terrain.npz").exists(), "Bake RM27 assets first")
    def test_rm27_climb_and_required_detour(self):
        terrain = Terrain()
        a, crest, b = [-8, -2], [-8, 0], [-8, 4.7]
        self.assertTrue(terrain.segment(a, crest))
        self.assertGreater(terrain.ground(crest)[0] - terrain.ground(a)[0], .19)
        self.assertEqual(terrain.component(a), terrain.component(b))
        self.assertFalse(terrain.segment(crest, b))

    @unittest.skipUnless((ASSETS / "terrain.npz").exists(), "Bake RM27 assets first")
    def test_both_waves_connect_regions_without_opening_the_rails(self):
        terrain = Terrain()
        west = [-9.5, -6.5]
        east = [9.5, 6.5]
        self.assertTrue(terrain.segment(west, [-5.65, -6.5]))
        self.assertTrue(terrain.segment(east, [5.65, 6.5]))
        self.assertNotEqual(terrain.component(west), 0)
        self.assertEqual(terrain.component(west), terrain.component(east))
        for side in (-1, 1):
            self.assertFalse(terrain.passable([side*7.6, side*5.5]))
            self.assertFalse(terrain.passable([side*7.6, side*7.5]))


if __name__ == "__main__":
    unittest.main()
