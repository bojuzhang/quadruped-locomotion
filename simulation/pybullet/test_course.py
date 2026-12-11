"""Regression checks for ray masks, corner boundaries and deforming collision heights."""

import unittest

import numpy as np
import pybullet as p

from course import Course
from robot import Robot


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.client = p.connect(p.DIRECT)
        self.course = Course("combined", "mixed")
        self.addCleanup(p.disconnect, self.client)
        self.addCleanup(self.course.assets.cleanup)

    def test_terrain_ray_ignores_robot_and_tape(self):
        ramp = self.course.sections["ramp"]
        xy = ramp.xy(ramp.length / 2)
        robot = Robot([*xy, 0.55], ramp.angle)
        self.assertEqual(len(robot.feet), 4)
        self.assertAlmostEqual(self.course.height(xy), 0.15, delta=0.001)
        self.assertAlmostEqual(self.course.height(self.course.turn.xy(0.75)), 0.0, places=5)

    def test_foot_radius_at_corner_and_return_end(self):
        corner = self.course.waypoints[0]
        # Outer corner is (+width/2,+width/2) from the centre of the right turn.
        xy = np.array([corner, corner + [0.28, 0.28], corner + [0.34, 0.34], self.course.turn.end])
        np.testing.assert_array_equal(self.course.outside(xy, 0.03), [False, True, True, True])

    def test_loaded_surface_and_rebound(self):
        sponge = self.course.sponge
        centre = sponge.seg.xy(0.75)
        edge = sponge.seg.xy(0.02)
        initial = self.course.height(centre)
        rim = self.course.height(edge)
        contact = [None] * 10
        contact[2], contact[6], contact[7], contact[9] = (
            sponge.body,
            [*centre, initial],
            [0, 0, 1],
            45.0,
        )
        for _ in range(100):
            sponge.step([contact])
        self.assertGreater(initial - self.course.height(centre), 0.005)
        self.assertAlmostEqual(self.course.height(edge), rim, places=5)
        for _ in range(140):
            sponge.step([])
        self.assertAlmostEqual(self.course.height(centre), initial, places=5)


if __name__ == "__main__":
    unittest.main()
