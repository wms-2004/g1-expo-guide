"""Real ICP receives the same ceiling-free map and live scan in isolated DDS."""
import json
import os
from pathlib import Path
import time

import numpy as np
import open3d as o3d
import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy,QoSProfile,qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header,String

from fast_lio_localization.core import cloud,fill_pose
from fast_lio_localization.localizer import Localizer
from fast_lio_localization.map_height import HeightProfile,load_policy,prepare_pcd

pytestmark=pytest.mark.skipif(not (
    os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232
    and os.environ.get('ROS_LOCALHOST_ONLY')=='1'),reason='Requires isolated localhost DDS')


@pytest.mark.parametrize('cropped_pcd',[False,True])
def test_real_icp_and_all_localization_displays_exclude_ceiling(tmp_path,cropped_pcd):
    config=Path(__file__).resolve().parents[1]/'config/map_height.yaml'
    x,y=np.meshgrid(np.arange(-2.7,2.7,.12),np.arange(-2.7,2.7,.12))
    floor=np.c_[x.ravel(),y.ravel(),np.full(x.size,-1.3)]
    roof=floor+np.array([0.,0.,2.7])
    # Walls constrain XY/yaw, and a low beam must remain as real obstacle data.
    y,z=np.meshgrid(np.arange(-2.7,2.7,.12),np.arange(-1.3,.8,.12))
    wall=np.c_[np.full(y.size,2.7),y.ravel(),z.ravel()]
    wall2=np.c_[y.ravel(),np.full(y.size,-2.7),z.ravel()]
    retained=np.r_[floor,wall,wall2,floor[:100]+np.array([0,0,1.2])]
    original=np.r_[retained,roof]
    path=tmp_path/'map.pcd';o3d.io.write_point_cloud(str(path),cloud(original))
    profile=HeightProfile.fit(original,load_policy(config))
    if cropped_pcd:prepare_pcd(path,load_policy(config))
    correction=np.diag([1.,-1.,-1.,1.]);correction[:3,3]=[.2,-.1,.1]
    scan_points=(original-correction[:3,3])@correction[:3,:3]
    rclpy.init(args=['--ros-args','-p','map_path:='+str(path),
        '-p','ceiling_filter_enabled:=true','-p','ceiling_filter_config:='+str(config),
        '-p','match_map_height_bounds:=true','-p','map_voxel:=0.01','-p','scan_voxel:=0.01'])
    localizer=Localizer();driver=rclpy.create_node('ceiling_test_driver')
    executor=SingleThreadedExecutor()
    for node in (localizer,driver):executor.add_node(node)
    observed={k:[] for k in ('/global_map','/scan_match_preview','/cur_scan_in_map','/submap')}
    latch=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for topic in observed:
        driver.create_subscription(PointCloud2,topic,lambda m,t=topic:observed[t].append(m),
            latch if topic=='/global_map' else 10)
    statuses=[]
    driver.create_subscription(String,'/localization/status',lambda m:statuses.append(json.loads(m.data)),latch)
    scan_pub=driver.create_publisher(PointCloud2,'/cloud_registered',qos_profile_sensor_data)
    odom_pub=driver.create_publisher(Odometry,'/Odometry',qos_profile_sensor_data)
    initial_pub=driver.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:executor.spin_once(timeout_sec=.02)
    def feed():
        header=Header(frame_id='camera_init',stamp=driver.get_clock().now().to_msg())
        scan_pub.publish(point_cloud2.create_cloud_xyz32(header,scan_points.astype(np.float32)))
        odom=Odometry(header=header,child_frame_id='body');odom.pose.pose.orientation.w=1.
        odom_pub.publish(odom)
    driver.create_timer(.1,feed)
    try:
        spin(.7)
        initial=PoseWithCovarianceStamped();initial.header.frame_id='map'
        fill_pose(initial.pose.pose,correction);initial_pub.publish(initial)
        deadline=time.monotonic()+12.
        while not any(s['state']=='accepted' for s in statuses) and time.monotonic()<deadline:spin(.1)
        accepted=[s for s in statuses if s['state']=='accepted']
        assert accepted,statuses
        counts=accepted[-1]['matching_points']
        assert counts['total']==len(original) and counts['ceiling_removed']==len(roof)
        assert counts['used']==len(retained)
        spin(.2)
        for topic,messages in observed.items():
            assert messages,topic
            xyz=point_cloud2.read_points_numpy(messages[-1],field_names=('x','y','z'))
            assert profile.mask(xyz).all(),topic
            assert xyz[:,2].max()<1.,topic
        np.testing.assert_allclose(localizer.transform,correction,atol=.02)
    finally:
        executor.shutdown()
        for node in (driver,localizer):node.destroy_node()
        rclpy.shutdown()
