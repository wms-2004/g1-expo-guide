"""Global correction filtering must preserve continuous 3D odometry motion."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from fast_lio_localization.core import filter_correction


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    t = np.eye(4)
    t[:3, 3] = xyz
    t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    return t


class CorrectionTests(unittest.TestCase):
    def update(self, previous, candidate, odom, alpha=.35):
        return filter_correction(previous, candidate, odom, alpha, .15, .10, np.deg2rad(5))

    def test_initial_pose_can_acquire_far_from_odom_origin(self):
        candidate = transform((5, -4, .6), (.02, .03, 1.))
        actual, _ = self.update(None, candidate, transform((100, 100, 10)))
        np.testing.assert_allclose(actual, candidate)

    def test_small_rotation_at_distant_origin_cannot_hide_a_large_body_jump(self):
        candidate = transform(rpy=(0, 0, .02))
        with self.assertRaisesRegex(ValueError, 'correction jump'):
            self.update(np.eye(4), candidate, transform((100, 0, 0)))

    def test_rotation_about_robot_is_allowed_without_large_origin_translation(self):
        odom = transform((100, 80, 2))
        body = odom.copy()
        body[:3, :3] = Rotation.from_euler('z', .02).as_matrix()
        candidate = body @ np.linalg.inv(odom)
        actual, step = self.update(np.eye(4), candidate, odom)
        np.testing.assert_allclose((actual @ odom)[:3, 3], odom[:3, 3], atol=1e-12)
        self.assertLess(step['xy'], 1e-12)

    def test_smoothed_correction_is_rigid_and_preserves_roll_pitch(self):
        candidate = transform((.10, -.08, .05), (.03, -.02, .01))
        actual, _ = self.update(np.eye(4), candidate, np.eye(4))
        np.testing.assert_allclose(actual[:3, 3], .35 * candidate[:3, 3])
        np.testing.assert_allclose(actual[:3, :3].T @ actual[:3, :3], np.eye(3), atol=1e-12)
        np.testing.assert_allclose(Rotation.from_matrix(actual[:3, :3]).as_rotvec(),
                                  .35 * Rotation.from_matrix(candidate[:3, :3]).as_rotvec())

    def test_real_stair_climb_and_turn_are_not_rejected_or_low_pass_filtered(self):
        previous = transform((2, 3, .4), (0, .02, .7))
        odom = transform((4, 1, 1.5), (.3, -.2, 2.))
        actual, step = self.update(previous, previous.copy(), odom)
        np.testing.assert_allclose(actual @ odom, previous @ odom, atol=1e-12)
        self.assertLess(step['z'], 1e-12)

    def test_xy_height_and_full_rotation_jumps_each_fail_closed(self):
        for candidate in (transform((.16, 0, 0)), transform((0, 0, .11)),
                          transform(rpy=(.10, 0, 0))):
            with self.assertRaises(ValueError):
                self.update(np.eye(4), candidate, np.eye(4))

    def test_invalid_initial_result_is_not_accepted(self):
        for candidate in (np.full((4, 4), np.nan), np.zeros((4, 4)), np.diag([1, 1, -1, 1])):
            with self.assertRaises(ValueError):
                self.update(None, candidate, np.eye(4))

    def test_reinitialization_and_alpha_one_apply_new_rigid_solution(self):
        candidate = transform((.04, .02, .02), (.01, .02, .03))
        actual, _ = self.update(np.eye(4), candidate, np.eye(4), alpha=1.)
        np.testing.assert_allclose(actual, candidate, atol=1e-12)


if __name__ == '__main__':
    unittest.main()
