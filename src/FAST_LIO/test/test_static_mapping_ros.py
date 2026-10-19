#!/usr/bin/env python3
"""Synthetic ROS integration only: no SDK, lidar hardware, or motion commands."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import yaml
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import Header, String


def stamp(sec):
    from builtin_interfaces.msg import Time
    ns = round(sec * 1e9)
    return Time(sec=ns // 1000000000, nanosec=ns % 1000000000)


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode().strip()
            if not line:
                continue
            if line.startswith('#'):
                continue
            key, *value = line.split()
            header[key] = value
            if key == 'DATA':
                break
        assert header['DATA'] == ['binary']
        assert all(s == '4' for s in header['SIZE'])
        assert all(t == 'F' for t in header['TYPE'])
        dtype = np.dtype([(field, '<f4') for field in header['FIELDS']])
        return np.frombuffer(f.read(), dtype=dtype).copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--binary', required=True)
    ap.add_argument('--config', required=True)
    ap.add_argument('--output-dir', required=True)
    a = ap.parse_args()
    out = Path(a.output_dir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    cfg = yaml.safe_load(Path(a.config).read_text())
    params = cfg['/**']['ros__parameters']
    params['common']['lid_topic'] = '/synthetic/cloud'
    params['common']['imu_topic'] = '/synthetic/imu'
    params['mapping'].update(initial_world_roll=0.0, level_world_to_gravity=False,
                             extrinsic_T=[0., 0., 0.], extrinsic_R=[1.,0.,0.,0.,1.,0.,0.,0.,1.])
    params['preprocess'].update(timestamp_unit=0, blind=0.5)
    params['point_filter_num'] = 1
    params['filter_size_surf'] = 0.25
    params['filter_size_map'] = 0.25
    params['static_map'].update(enabled=True, output_file=str(out/'scans_static.pcd'),
                                min_range=0.5, publish_period=0.2)
    params['pcd_save'].update(pcd_save_en=True, interval=-1)
    (out/'config.yaml').write_text(yaml.safe_dump(cfg))
    os.environ.setdefault('ROS_DOMAIN_ID', '198')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    os.environ['ROS_LOG_DIR'] = str(out/'ros_log')
    rclpy.init()
    node = rclpy.create_node('static_map_synthetic_test')
    cloud_pub = node.create_publisher(PointCloud2, '/synthetic/cloud', qos_profile_sensor_data)
    imu_pub = node.create_publisher(Imu, '/synthetic/imu', qos_profile_sensor_data)
    statuses, odom, static_sizes = [], [], []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/static_map/status', lambda m: statuses.append(json.loads(m.data)), qos)
    node.create_subscription(Odometry, '/Odometry',
        lambda m: odom.append([m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z]), 10)
    node.create_subscription(PointCloud2, '/static_map', lambda m: static_sizes.append(m.width*m.height), qos)
    log = open(out/'mapping.log', 'w')
    proc = subprocess.Popen([a.binary, '--ros-args', '--params-file', str(out/'config.yaml')],
                            stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic()+10
        while cloud_pub.get_subscription_count() == 0 or imu_pub.get_subscription_count() == 0:
            assert proc.poll() is None, 'FAST-LIO exited before subscribing'
            if time.monotonic()>deadline:
                raise RuntimeError('Timed out waiting for input subscriptions')
            rclpy.spin_once(node, timeout_sec=0.05)
        # A fixed room makes all six pose dimensions observable.
        room = []
        for y in np.arange(-3,3.01,.15):
            for z in np.arange(-1,2.01,.15): room.append([8.,y,z,20.])
        for x in np.arange(1,8.01,.15):
            for z in np.arange(-1,2.01,.15):
                room.extend([[x,-3.,z,20.],[x,3.,z,20.]])
            for y in np.arange(-3,3.01,.15):
                room.extend([[x,y,-1.,20.],[x,y,2.,20.]])
        room = np.asarray(room)
        dtype = np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('intensity','<f4'),('time','<f4'),('ring','<u2')])
        fields = [PointField(name=name,offset=dtype.fields[name][1],datatype=PointField.FLOAT32,count=1)
                  for name in ['x','y','z','intensity','time']]
        fields.append(PointField(name='ring',offset=20,datatype=PointField.UINT16,count=1))
        base, imu_index = 1000., 0
        for frame in range(85):
            begin = base + frame*.1
            pts = room.copy()
            if 20 <= frame < 40:
                # Real occlusion: replace the affected wall returns, never add
                # both foreground and background returns along the same ray.
                mask = (pts[:,0] == 8) & (np.abs(pts[:,1])<1.5) & (np.abs(pts[:,2])<1.0)
                pts[mask,:3] *= .25
                pts[mask,3] = 100
            data = np.zeros(len(pts),dtype=dtype)
            for i,key in enumerate(['x','y','z','intensity']): data[key]=pts[:,i]
            data['time'] = np.linspace(0,.099,len(pts))
            data['ring'] = np.arange(len(pts))%4
            msg = PointCloud2(header=Header(stamp=stamp(begin),frame_id='synthetic_lidar'),height=1,
                width=len(data),fields=fields,is_bigendian=False,point_step=dtype.itemsize,
                row_step=len(data)*dtype.itemsize,data=data.tobytes(),is_dense=True)
            while base+imu_index*.005 <= begin+.11:
                imu = Imu(); imu.header.stamp=stamp(base+imu_index*.005)
                imu.linear_acceleration.z=9.81; imu.orientation.w=1.
                imu_pub.publish(imu); imu_index+=1
            cloud_pub.publish(msg)
            deadline = time.monotonic()+.1
            while time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.005)
            assert proc.poll() is None, 'FAST-LIO exited during mapping'
        deadline = time.monotonic()+.5
        while time.monotonic()<deadline: rclpy.spin_once(node,timeout_sec=.02)
    finally:
        if proc.poll() is None: proc.send_signal(signal.SIGINT)
        try: proc.wait(timeout=10)
        except subprocess.TimeoutExpired: proc.kill(); proc.wait(); raise
        log.close()
        node.destroy_node(); rclpy.shutdown()
    points = read_pcd(out/'scans_static.pcd')
    ghost = (points['x']>1.7)&(points['x']<2.3)&(np.abs(points['y'])<.6)&(np.abs(points['z'])<.5)
    report = dict(exit_code=proc.returncode, odometry_messages=len(odom),
                  max_odom_displacement=float(np.linalg.norm(odom,axis=1).max()) if odom else None,
                  static_map_messages=len(static_sizes), pcd_points=len(points),
                  remaining_foreground_points=int(ghost.sum()), status=statuses[-1] if statuses else None,
                  max_removed_total=max((s['removed_total'] for s in statuses), default=0))
    (out/'report.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
    assert proc.returncode == 0
    assert len(odom)>50 and len(static_sizes)>3 and len(points)>500
    assert report['max_odom_displacement']<0.15
    assert report['max_removed_total']>0
    assert report['remaining_foreground_points']==0
    assert report['status']['capacity_drops']==0 and report['status']['queue_drops']==0
    print('ROS publication, remove/reinsert, odometry continuity and static PCD export passed')


if __name__ == '__main__': main()
