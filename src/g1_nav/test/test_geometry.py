import math
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from g1_nav.geometry import navigation_pose, local_points, body_velocity, healthy


class GeometryTest(unittest.TestCase):
    def test_inverted_sensor_heading_and_offset(self):
        odom = np.eye(4)
        odom[:3, :3] = Rotation.from_euler('xyz', [math.pi, 0, 0.8]).as_matrix()
        odom[:3, 3] = [3, 4, 0.2]
        pose = navigation_pose(odom, [math.pi, 0, 0], [0, 0, 1.2])
        np.testing.assert_allclose(pose[:3, 3], [3, 4, -1.0], atol=1e-10)
        np.testing.assert_allclose(pose[:3, :3], Rotation.from_euler('z', 0.8).as_matrix(), atol=1e-10)

    def test_cloud_roundtrip_with_nonzero_position(self):
        sensor = np.eye(4)
        sensor[:3, :3] = Rotation.from_euler('z', 1.2).as_matrix()
        sensor[:3, 3] = [20, -10, 0.4]
        points = np.array([[1, 2, 3], [4, 5, 6]])
        world = points @ sensor[:3, :3].T + sensor[:3, 3]
        np.testing.assert_allclose(local_points(world, sensor), points)

    def test_velocity_is_in_body_axes(self):
        before = np.eye(4)
        before[:3, :3] = Rotation.from_euler('z', math.pi/2).as_matrix()
        after = before.copy()
        after[1, 3] = 0.02
        np.testing.assert_allclose(body_velocity(before, after, 0.1), [0.2, 0, 0], atol=1e-10)

    def test_yaw_wrap(self):
        before, after = np.eye(4), np.eye(4)
        before[:3, :3] = Rotation.from_euler('z', math.pi-0.01).as_matrix()
        after[:3, :3] = Rotation.from_euler('z', -math.pi+0.01).as_matrix()
        self.assertAlmostEqual(body_velocity(before, after, 0.1)[2], 0.2)

    def test_watchdog(self):
        limits = [0.4, 0.6, 0.6, 6.0]
        self.assertTrue(healthy([0.1, 0.1, 0.1, 2], limits))
        for ages in ([1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 7], [0, 0, 0, math.inf]):
            self.assertFalse(healthy(ages, limits))


if __name__ == '__main__':
    unittest.main()
