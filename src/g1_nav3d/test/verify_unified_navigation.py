#!/usr/bin/env python3
"""All navigation stages in localhost DDS; bridge is forced to dry_run.

Synthetic odometry/cloud/correction replace hardware localization. No Unitree
SDK initialization or commands. Tests the real new map and unified launch.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

os.environ['ROS_DOMAIN_ID']='196'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ['RMW_IMPLEMENTATION']='rmw_fastrtps_cpp'
os.environ['PYTHONNOUSERSITE']='1'
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,TransformStamped,Twist
from nav_msgs.msg import Odometry,Path as NavPath
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import String
from std_srvs.srv import SetBool
from scipy.spatial.transform import Rotation
from tf2_ros import StaticTransformBroadcaster
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.voxelmap import VoxelMap


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--map',required=True)
    ap.add_argument('--output-dir',required=True)
    ap.add_argument('--start',nargs=2,type=float)
    ap.add_argument('--goal',nargs=2,type=float)
    ap.add_argument('--expected-max-forward',type=float,default=1.)
    ap.add_argument('--feed-floor-cloud',action='store_true')
    a=ap.parse_args();out=Path(a.output_dir);out.mkdir(parents=True,exist_ok=True)
    os.environ['ROS_LOG_DIR']=str(out/'ros_log')
    v=VoxelMap.load(a.map);T=np.array(v.meta.get('level_transform',np.eye(4)))
    from scipy import ndimage
    from g1_nav3d.params import load_config
    from g1_nav3d.planner3d import build_layers,plan_path
    cfg=load_config();layers=build_layers(v,cfg['robot_model'],cfg['cost_model'])
    if a.start is not None and a.goal is not None:
        start=np.r_[a.start,v.ground_height[tuple(v.world_to_idx([*a.start,0])[:2])]]
        end=np.r_[a.goal,v.ground_height[tuple(v.world_to_idx([*a.goal,0])[:2])]]
    else:
        labels,_=ndimage.label(layers.traversable.any(axis=2))
        sizes=np.bincount(labels.ravel());sizes[0]=0
        component=labels==sizes.argmax()
        cells=np.argwhere(component)
        clearance=ndimage.distance_transform_edt(component)
        seed=cells[np.argmax(clearance[tuple(cells.T)])]
        start=np.r_[v.origin[:2]+(seed+.5)*v.res,v.ground_height[tuple(seed)]]
        end=None
        for ij in cells[::max(1,len(cells)//300)]:
            target=np.r_[v.origin[:2]+(ij+.5)*v.res,v.ground_height[tuple(ij)]]
            if not 2.5<=np.linalg.norm(target[:2]-start[:2])<=4.:continue
            candidate,info=plan_path(v,start,target,cfg['robot_model'],cfg['cost_model'],region_margin=(1.,))
            if candidate is not None and info.get('route')=='direct':end=target;break
        assert end is not None,'No verified direct test route on this map'
    position=(start+[0,0,1.3]-T[:3,3])@T[:3,:3]
    yaw=math.atan2(*(end[:2]-start[:2])[::-1])
    body=Rotation.from_matrix(T[:3,:3].T)*Rotation.from_euler('z',yaw)*Rotation.from_euler('x',np.pi)
    rclpy.init();node=rclpy.create_node('unified_navigation_dry_test')
    odom_pub=node.create_publisher(Odometry,'/Odometry',10)
    cloud_pub=node.create_publisher(PointCloud2,'/cloud_registered',10)
    correction_pub=node.create_publisher(Odometry,'/map_to_odom',10)
    goal_pub=node.create_publisher(PoseStamped,'/goal_pose',10)
    velocities=[];plans=[];states=[]
    ii=np.argwhere(np.isfinite(v.ground_height))
    floor=np.c_[v.origin[:2]+(ii+.5)*v.res,v.ground_height[tuple(ii.T)]]
    floor=(floor-T[:3,3])@T[:3,:3]
    floor_bytes=floor.astype(np.float32).tobytes() if a.feed_floor_cloud else b''
    node.create_subscription(Twist,'/nav/hardware_cmd_vel',lambda m:velocities.append(
        (time.monotonic(),m.linear.x,m.angular.z)),10)
    node.create_subscription(NavPath,'/nav3d/plan',lambda m:plans.append(len(m.poses)),10)
    node.create_subscription(String,'/nav/bridge_status',lambda m:states.append(m.data),
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    bc=StaticTransformBroadcaster(node)
    tr=TransformStamped();tr.header.frame_id='map';tr.child_frame_id='camera_init'
    tr.header.stamp=node.get_clock().now().to_msg();tr.transform.rotation.w=1.;bc.sendTransform(tr)
    fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
    q=body.as_quat()
    def feed():
        stamp=node.get_clock().now().to_msg()
        od=Odometry();od.header.stamp=stamp;od.header.frame_id='camera_init';od.child_frame_id='body'
        p=od.pose.pose.position;p.x,p.y,p.z=map(float,position)
        rot=od.pose.pose.orientation;rot.x,rot.y,rot.z,rot.w=map(float,q)
        odom_pub.publish(od)
        cloud=PointCloud2();cloud.header=od.header;cloud.height=1;cloud.width=len(floor) if a.feed_floor_cloud else 0
        cloud.fields=fields;cloud.point_step=12;cloud.row_step=12*cloud.width;cloud.is_dense=True;cloud.data=floor_bytes
        cloud_pub.publish(cloud)
        corr=Odometry();corr.header.stamp=stamp;corr.header.frame_id='map';corr.child_frame_id='camera_init'
        corr.pose.pose.orientation.w=1.;correction_pub.publish(corr)
    node.create_timer(.05,feed)
    def spin(sec):
        stop=time.monotonic()+sec
        while time.monotonic()<stop:rclpy.spin_once(node,timeout_sec=.02)
    def goal():
        g=PoseStamped();g.header.frame_id='map_level' if 'level_transform' in v.meta else v.frame_id;g.header.stamp=node.get_clock().now().to_msg()
        g.pose.position.x,g.pose.position.y=map(float,end[:2])
        g.pose.orientation.z=math.sin(yaw/2);g.pose.orientation.w=math.cos(yaw/2)
        goal_pub.publish(g)
    log=open(out/'launch.log','w')
    process=subprocess.Popen(['ros2','launch','g1_nav3d','navigation_ui.launch.py',f'map:={a.map}',
        'start_localization:=false','start_lidar_bridge:=false','rviz:=false','dry_run:=true',
        'auto_enable_motion:=true','prepare_walkrun_on_enable:=false'],stdout=log,stderr=subprocess.STDOUT,
        start_new_session=True)
    try:
        spin(5)
        assert process.poll() is None
        assert goal_pub.get_subscription_count()>=3
        assert velocities and all(v==0 and w==0 for _,v,w in velocities),'Startup must stay still before a new goal'
        goal();spin(9)
        assert max(plans,default=0)>2,'No route reached /nav3d/plan'
        max_v=max(v for _,v,w in velocities)
        assert max_v>.05,'Unified bridge did not receive/accept the planned velocity'
        assert max_v<=a.expected_max_forward+1e-6,'Terrain speed cap was exceeded'
        assert any('dry_run ready' in s for s in states)
        client=node.create_client(SetBool,'/nav/enable_motion')
        assert client.wait_for_service(timeout_sec=5)
        request=SetBool.Request();request.data=False;future=client.call_async(request)
        deadline=time.monotonic()+5
        while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.02)
        assert future.done() and future.result().success
        spin(.5);stopped=time.monotonic();goal();spin(1)
        assert all(v==0 and w==0 for t,v,w in velocities if t>=stopped),'An explicit stop must remain disabled'
        report=dict(dry_run=True,start=start.tolist(),goal=end.tolist(),feed_floor_cloud=a.feed_floor_cloud,plan_messages=len(plans),max_plan_points=max(plans),
                    velocity_messages=len(velocities),max_forward=max_v,
                    max_angular=max(abs(w) for _,v,w in velocities),startup_stays_still=True,
                    automatic_goal_execution=True,stop_remains_disabled=True,last_bridge_status=states[-1])
        (out/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
    finally:
        os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.shutdown()
    print('Unified navigation dry-run passed; no hardware motion was performed')


if __name__=='__main__':main()
