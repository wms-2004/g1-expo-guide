import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from fast_lio_localization.core import map_height_mask


class MapHeightMaskTests(unittest.TestCase):
    def test_cropped_roof_is_excluded_but_supported_ground_and_walls_remain(self):
        points=np.array([[0,0,-1.3],[1,0,.5],[1,1,1.18],[0,0,1.4],[0,0,-3.],[np.nan,0,0.]])
        np.testing.assert_array_equal(map_height_mask(points,np.eye(4),(-2.36,1.1),.1),
                                      [True,True,True,False,False,False])

    def test_uses_map_height_after_full_transform_including_inverted_sensor(self):
        t=np.eye(4);t[:3,:3]=Rotation.from_euler('x',np.pi).as_matrix();t[2,3]=.5
        points=np.array([[0,0,1.8],[0,0,-1.],[0,0,-.5]])
        np.testing.assert_array_equal(map_height_mask(points,t,(-1.4,1.1),.0),[True,False,True])

    def test_multilevel_map_retains_high_platform_points(self):
        points=np.array([[0,0,0],[1,0,3.],[2,0,7.],[3,0,9.]])
        np.testing.assert_array_equal(map_height_mask(points,np.eye(4),(-.1,8.),.1),[True,True,True,False])

    def test_invalid_bounds_and_padding_are_rejected(self):
        for bounds,padding in [((2.,1.),.1),((0.,1.),-.1),((0.,np.inf),.1)]:
            with self.assertRaises(ValueError):map_height_mask([[0,0,0]],np.eye(4),bounds,padding)

    def test_bad_initial_height_cannot_pass_by_retaining_only_a_small_subset(self):
        import time
        from types import SimpleNamespace
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Header
        from sensor_msgs_py import point_cloud2
        from fast_lio_localization.localizer import Localizer
        points=np.zeros((100,3),np.float32);points[:90,2]=10.
        header=Header(frame_id='camera_init')
        scan=point_cloud2.create_cloud_xyz32(header,points)
        odom=Odometry(header=header,child_frame_id='body');odom.pose.pose.orientation.w=1.
        states=[]
        node=SimpleNamespace(future=None,latest=(scan,odom),latest_seq=1,last_seq=-1,
            initial=np.eye(4),transform=None,latest_received=time.monotonic(),
            points=np.array([[0,0,-1.],[1,1,1.]]),
            p=dict(max_scan_age=1.,match_map_height_bounds=True,map_height_padding=.1,min_height_retained_fraction=.5),
            get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=0)),
            status=lambda reason,**kw:states.append((reason,kw)))
        Localizer.start_match(node)
        self.assertEqual(states,[('outside_map_height',dict(retained=10,total=100))])
        self.assertIsNone(node.future)


if __name__=='__main__':unittest.main()
