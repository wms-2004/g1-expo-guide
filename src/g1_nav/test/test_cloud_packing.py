import numpy as np
import pytest
pytest.importorskip('rclpy')
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2
from g1_nav.adapter import xyz_cloud


def test_vector_packing_matches_ros_xyz32_payload():
    pts=np.array([[.1,-.3,1.2],[2.,3.,4.]],dtype=np.float64)
    header=Header(frame_id='nav_sensor')
    old=point_cloud2.create_cloud_xyz32(header,pts.astype(np.float32))
    new=xyz_cloud(header,pts)
    assert bytes(new.data)==bytes(old.data)
    assert new.fields==old.fields and new.row_step==old.row_step
    assert new.header==old.header and new.point_step==old.point_step
    assert np.allclose(point_cloud2.read_points_numpy(new),pts)


def test_empty_and_non_contiguous_xyz_inputs():
    assert xyz_cloud(Header(),np.empty((0,3))).width==0
    pts=np.arange(30,dtype=np.float32).reshape(10,3)[::2]
    msg=xyz_cloud(Header(),pts)
    assert np.array_equal(point_cloud2.read_points_numpy(msg),pts)
