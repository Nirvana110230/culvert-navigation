import math
import unittest

from simulation_math import Pose, advance, compose, inverse, project, ray_circle


class GeometryTest(unittest.TestCase):
    def test_constant_twist_is_a_circular_arc_and_reversible(self):
        start = Pose(0., 0., 0.)
        end = advance(start, 1., 1., math.pi / 2)
        self.assertAlmostEqual(end.x, 1.)
        self.assertAlmostEqual(end.y, 1.)
        back = advance(end, -1., -1., math.pi / 2)
        self.assertAlmostEqual(back.x, start.x)
        self.assertAlmostEqual(back.y, start.y)
        self.assertAlmostEqual(back.yaw, start.yaw)

    def test_imu_lever_arm_round_trip_includes_rotation(self):
        base = Pose(1.0, 2.0, -0.8, 0.2)
        imu_from_base = Pose(0.15, 0.02, 0.10, -0.08)
        estimated_base = compose(compose(base, inverse(imu_from_base)), imu_from_base)
        for key in ('x', 'y', 'yaw', 'z'):
            self.assertAlmostEqual(getattr(estimated_base, key), getattr(base, key))

    def test_reverse_path_progress_uses_order_but_heading_stays_forward(self):
        points = [Pose(2., 0., 0.), Pose(1., 0., 0.), Pose(0., 0., 0.)]
        progress, lateral, heading = project(Pose(0.7, 0.1, 0.), points)
        self.assertAlmostEqual(progress, 1.3)
        self.assertAlmostEqual(lateral, 0.1)
        self.assertAlmostEqual(heading, 0.)

    def test_ray_stops_at_nearest_obstacle_boundary(self):
        self.assertAlmostEqual(ray_circle(0., 0., 1., 0., 0.5, 0., 0.1), 0.4)
        self.assertIsNone(ray_circle(0., 0., -1., 0., 0.5, 0., 0.1))


if __name__ == '__main__':
    unittest.main()
