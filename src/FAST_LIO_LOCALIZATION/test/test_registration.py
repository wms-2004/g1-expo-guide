import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Pose
from fast_lio_localization.core import cloud, crop_map, register, pose_matrix, fill_pose


class RegistrationTests(unittest.TestCase):
    def test_nonzero_odom_initial_pose(self):
        odom = np.eye(4)
        odom[:3, :3] = Rotation.from_euler('z', 0.6).as_matrix()
        odom[:3, 3] = [4, -3, 1]
        correction = np.eye(4)
        correction[:3, :3] = Rotation.from_euler('z', -0.3).as_matrix()
        correction[:3, 3] = [2, 5, -1]
        initial = correction @ odom
        np.testing.assert_allclose(pose_matrix(fill_pose(Pose(), initial)) @ np.linalg.inv(odom), correction, atol=1e-12)

    def test_360_crop_has_real_range_limit(self):
        points = np.array([[2,0,0], [-2,0,0], [-100,0,0], [0,100,0]], float)
        result = crop_map(points, np.eye(4), 10, 2*np.pi)
        np.testing.assert_allclose(np.asarray(result.points), points[:2])

    def test_icp_recovers_known_transform(self):
        rng = np.random.default_rng(4)
        xyz = rng.uniform([-3,-2,-1], [3,2,1], (2000,3))
        expected = np.eye(4)
        expected[:3,:3] = Rotation.from_euler('xyz', [0.02,-0.03,0.12]).as_matrix()
        expected[:3,3] = [0.4,-0.3,0.2]
        target = xyz @ expected[:3,:3].T + expected[:3,3]
        result = register(cloud(xyz), cloud(target), np.eye(4), 0.03,0.03,0.5,60)
        self.assertGreater(result.fitness, 0.99)
        np.testing.assert_allclose(result.transformation, expected, atol=0.003)

    def test_empty_target_rejected(self):
        with self.assertRaises(ValueError):
            register(cloud([[0,0,0]]), cloud([]), np.eye(4),0.1,0.4,1,20)


if __name__ == '__main__':
    unittest.main()

class InvertedPoseTests(unittest.TestCase):
    def test_planar_hint_preserves_inverted_body(self):
        from fast_lio_localization.core import planar_initial_body
        pose = Pose()
        pose.orientation.w = 1.0
        actual = planar_initial_body(pose, 0.3, np.pi, 0.0)
        np.testing.assert_allclose(actual[:3,:3], np.diag([1,-1,-1]), atol=1e-12)
        self.assertAlmostEqual(actual[2,3], 0.3)
