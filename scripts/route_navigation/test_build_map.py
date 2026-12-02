import math
import tempfile
import unittest
from pathlib import Path

import numpy as np
from build_map import Grid, encode_map, raster_footprint, select_path


class MapTests(unittest.TestCase):
    def test_ros_image_is_flipped_and_distinguishes_unknown(self):
        with tempfile.TemporaryDirectory() as temp:
            grid = Grid(np.array([-1.0, -2.0]), 0.05, 3, 2)
            state = np.array([[0, 100, -1], [-1, 0, 100]], dtype=np.int8)
            out = Path(temp)
            encode_map(out, grid, state)
            header, pixels = (out / "corridor.pgm").read_bytes().split(b"255\n", 1)
            self.assertEqual(header, b"P5\n3 2\n")
            self.assertEqual(list(pixels), [205, 254, 0, 254, 0, 205])
            self.assertIn("origin: [-1.0, -2.0, 0.0]", (out / "corridor.yaml").read_text())

    def test_footprint_rejects_unknown_or_occupied_cells_at_center_or_edge(self):
        grid = Grid(np.array([0.0, 0.0]), 0.05, 20, 20)
        free = np.zeros((20, 20), dtype=np.int8)
        self.assertTrue(raster_footprint(grid, free, .5, .5, math.pi / 4))
        free[10, 10] = -1
        self.assertFalse(raster_footprint(grid, free, .5, .5, math.pi / 4))
        free[10, 10] = 0
        free[10, 14] = 100
        self.assertFalse(raster_footprint(grid, free, .5, .5, 0.0, margin=.02))

    def test_straight_route_shorten_and_reject_unmeasured_space(self):
        grid = Grid(np.array([-1.0, -1.0]), 0.05, 200, 40)
        t = np.linspace(0, 10, 101)
        trace = np.column_stack((t, t * .6, .015 * np.sin(t), t * 0))
        free = np.zeros((grid.height, grid.width), dtype=np.int8)
        route = select_path(grid, free, trace, 0.0, 10.0, 4.0)
        self.assertGreater(len(route["points"]), 60)
        self.assertEqual(route["direction"], 1)
        free[:, :] = -1
        with self.assertRaisesRegex(ValueError, "footprint"):
            select_path(grid, free, trace, 0.0, 10.0, 4.0)


if __name__ == "__main__":
    unittest.main()
