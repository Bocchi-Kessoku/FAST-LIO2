#!/usr/bin/env python3
"""Coordinate tests; run on ROS Noetic with python3 -m unittest discover."""
import importlib.util
from pathlib import Path
import unittest

import numpy as np
from tf.transformations import quaternion_from_euler, quaternion_matrix

path = Path(__file__).resolve().parents[1] / 'scripts' / 'fastlio_to_mavros.py'
spec = importlib.util.spec_from_file_location('bridge', path)
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


class CoordinateTest(unittest.TestCase):
    def test_gravity_points_down_after_alignment(self):
        for g in ([0., 0., -9.81], [0., 0., 9.81], [2., -3., -9.],
                  [-5., 4., 2.]):
            with self.subTest(g=g):
                q = bridge.gravity_alignment(g, yaw_deg=37.)
                r = quaternion_matrix(q)[:3, :3]
                np.testing.assert_allclose(r.dot(g), [0., 0., -np.linalg.norm(g)], atol=1e-10)
                np.testing.assert_allclose(r.T.dot(r), np.eye(3), atol=1e-10)
                self.assertAlmostEqual(np.linalg.det(r), 1.)

    def test_heading_turns_forward_into_left_in_ros(self):
        world = bridge.gravity_alignment([0., 0., -9.81], yaw_deg=90.)
        p, q = bridge.transform_pose([6., 6., 7.], [0., 0., 0., 1.], world,
                                     [0., 0., 0., 1.], [5., 6., 7.])
        np.testing.assert_allclose(p, [0., 1., 0.], atol=1e-12)
        np.testing.assert_allclose(quaternion_matrix(q)[:3, 0], [0., 1., 0.], atol=1e-12)

    def test_mount_rotation_is_inverted(self):
        mount = quaternion_from_euler(0., 0., np.pi / 2.)
        _, q = bridge.transform_pose([0., 0., 0.], [0., 0., 0., 1.],
                                     [0., 0., 0., 1.], mount, [0., 0., 0.])
        np.testing.assert_allclose(quaternion_matrix(q)[:3, 0], [0., -1., 0.], atol=1e-12)

    def test_tilted_start_keeps_real_roll_pitch(self):
        actual = quaternion_matrix(quaternion_from_euler(.35, -.2, .6))[:3, :3]
        gravity_in_initial_imu = actual.T.dot([0., 0., -9.81])
        leveled = quaternion_matrix(bridge.gravity_alignment(gravity_in_initial_imu))[:3, :3]
        # The remaining difference from the true world is only a heading.
        residual = actual.dot(leveled.T)
        np.testing.assert_allclose(residual.dot([0., 0., 1.]), [0., 0., 1.], atol=1e-12)
        self.assertGreater(np.linalg.norm(leveled[:2, 2]), .1)

    def test_source_frame_origin_is_subtracted_before_rotation(self):
        world = bridge.gravity_alignment([3., 2., -8.])
        p, _ = bridge.transform_pose([100., -30., 7.], [0., 0., 0., 1.],
                                     world, [0., 0., 0., 1.], [100., -30., 7.])
        np.testing.assert_allclose(p, np.zeros(3), atol=1e-12)

    def test_invalid_orientation_and_gravity_are_rejected(self):
        for q in ([0., 0., 0., 0.], [np.nan, 0., 0., 1.], [0., np.inf, 0., 1.]):
            with self.assertRaises(ValueError):
                bridge.unit_quaternion(q)
        for g in ([0., 0., 0.], [np.nan, 0., -9.81], [0., -np.inf, 0.]):
            with self.assertRaises(ValueError):
                bridge.gravity_alignment(g)


if __name__ == '__main__':
    unittest.main()
