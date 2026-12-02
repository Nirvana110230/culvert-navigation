import json
import math
import tempfile
import unittest
from pathlib import Path

from route_geometry import StaticGrid, load_route


class GeometryTest(unittest.TestCase):
    def test_unknown_and_occupied_are_unsafe(self):
        cells = [0] * 400
        grid = StaticGrid(20, 20, 0.1, (0.0, 0.0, 0.0), cells)
        self.assertTrue(grid.footprint_free((1.05, 1.05, 0.0)))
        cells[12 * 20 + 10] = -1
        self.assertFalse(grid.footprint_free((1.05, 1.05, 0.0)))
        cells[12 * 20 + 10] = 100
        self.assertFalse(grid.footprint_free((1.05, 1.05, 0.0)))
        self.assertFalse(grid.footprint_free((0.04, 0.04, math.pi / 4)))

    def test_reverse_heading_and_resume(self):
        route = dict(frame="map", id="branch", segments=[
            dict(name="in", direction=1, speed=0.2, points=[[0, 0, 0], [1, 0, 0]]),
            dict(name="out", direction=-1, speed=0.15, points=[[1, 0, 0], [0, 0, 0]])])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "route.json"
            path.write_text(json.dumps(route))
            _, (_, reverse) = load_route(path)
            self.assertAlmostEqual(reverse.project(0.6, 0.05)[1], 0.4)
            self.assertAlmostEqual(reverse.remaining(0.4)[0][0], 0.6)
            self.assertEqual(reverse.remaining(0.4)[0][2], 0.0)
            route["segments"][1]["points"][1][2] = math.pi
            path.write_text(json.dumps(route))
            with self.assertRaises(ValueError):
                load_route(path)


if __name__ == "__main__":
    unittest.main()
