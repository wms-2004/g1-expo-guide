"""Accepted TF and matched-cloud display must share the applied correction."""
from concurrent.futures import Future
from types import SimpleNamespace
import time
import unittest
import numpy as np
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2
from fast_lio_localization.core import cloud, pose_matrix
from fast_lio_localization.localizer import Localizer, RegistrationAssessment
from fast_lio_localization.structural_match import StructuralMatch


class LocalizerCorrectionTests(unittest.TestCase):
    def job(self, dx=.1, age=0., fitness=.99):
        correction, scans, states, warnings = [], [], [], []
        candidate = np.eye(4)
        candidate[0, 3] = dx
        future = Future()
        future.set_result(SimpleNamespace(fitness=fitness, inlier_rmse=.1, transformation=candidate))
        source = cloud([[3., 4., 0.]])
        header = Header(frame_id='camera_init')
        p = dict(fitness_threshold=.95, max_rmse=.2, max_scan_age=1., correction_alpha=.35,
            max_correction_xy=.15, max_correction_z=.1, max_correction_angle=.0873, map_frame='map', odom_frame='camera_init')
        node = SimpleNamespace(future=future, generation=0, transform=np.eye(4), p=p,
            job=(0, header, header.stamp, source, cloud([[3., 4., 0.]]), np.eye(4), time.monotonic()-age),
            status=lambda state, **kw: states.append((state, kw)),
            get_logger=lambda: SimpleNamespace(error=warnings.append, info=lambda *a: None,
                warning=lambda text, **kw: warnings.append(text)),
            correction_pub=SimpleNamespace(publish=correction.append),
            scan_pub=SimpleNamespace(publish=scans.append),
            submap_pub=SimpleNamespace(publish=lambda *a: None))
        return node, correction, scans, states

    def test_display_and_tf_use_filtered_result(self):
        node, corrections, scans, states = self.job()
        Localizer.finish_match(node)
        applied = pose_matrix(corrections[0].pose.pose)
        self.assertAlmostEqual(applied[0, 3], .035)
        points = point_cloud2.read_points_numpy(scans[0], field_names=('x', 'y', 'z'))
        np.testing.assert_allclose(points, [[3.035, 4., 0.]], atol=1e-6)
        self.assertEqual(states[-1][0], 'accepted')

    def test_large_jump_does_not_publish_or_refresh_localization(self):
        node, corrections, scans, states = self.job(dx=.2)
        Localizer.finish_match(node)
        self.assertEqual(corrections, [])
        self.assertEqual(scans, [])
        self.assertEqual(states[-1][0], 'rejected_jump')
        np.testing.assert_equal(node.transform, np.eye(4))

    def test_slow_worker_result_cannot_refresh_health(self):
        node, corrections, scans, states = self.job(age=1.1)
        Localizer.finish_match(node)
        self.assertEqual(corrections, [])
        self.assertEqual(scans, [])
        self.assertEqual(states[-1][0], 'stale_result')

    def test_nan_quality_never_counts_as_healthy(self):
        node, corrections, scans, states = self.job(fitness=float('nan'))
        Localizer.finish_match(node)
        self.assertEqual(corrections, [])
        self.assertEqual(scans, [])
        self.assertEqual(states[-1][0], 'rejected_quality')

    def test_structural_corroboration_uses_existing_correction_bounds(self):
        for dx in (.1, .2):
            node, corrections, _, states = self.job(dx=dx, fitness=.93)
            result = node.future.result()
            node.future = Future()
            node.future.set_result(RegistrationAssessment(result.fitness,
                result.inlier_rmse, result.transformation, np.eye(4),
                StructuralMatch(300, .88, .09, .03, .2)))
            node.transform = None  # Initial activation also respects these bounds.
            Localizer.finish_match(node)
            if dx == .1:
                self.assertEqual(states[-1][0], 'accepted')
                self.assertEqual(states[-1][1]['method'], 'structure')
                self.assertAlmostEqual(pose_matrix(corrections[0].pose.pose)[0, 3], .035)
            else:
                self.assertEqual(states[-1][0], 'rejected_jump')
                self.assertEqual(corrections, [])

    def test_result_from_previous_initial_pose_is_discarded(self):
        node, corrections, scans, states = self.job()
        node.generation = 1
        Localizer.finish_match(node)
        self.assertEqual(corrections, [])
        self.assertEqual(scans, [])
        self.assertEqual(states, [])


if __name__ == '__main__':
    unittest.main()
