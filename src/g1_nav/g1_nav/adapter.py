"""Separate navigation TF branch; never changes FAST-LIO or ICP frames."""
import math
import signal
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from message_filters import Subscriber, ApproximateTimeSynchronizer
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation
from .geometry import matrix, navigation_pose, local_points, body_velocity


def xyz_cloud(header, points):
    """Pack the same XYZ32 message without a Python loop over every point."""
    xyz=np.ascontiguousarray(points,dtype='<f4').reshape(-1,3)
    return PointCloud2(header=header,height=1,width=len(xyz),
        fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1)
                for i,k in enumerate(('x','y','z'))],
        is_bigendian=False,point_step=12,row_step=12*len(xyz),
        data=xyz.tobytes(),is_dense=bool(np.isfinite(xyz).all()))


class Adapter(Node):
    def __init__(self):
        super().__init__('nav_adapter')
        defaults = dict(odom_frame='camera_init', body_frame='body',
            base_frame='nav_base', sensor_frame='nav_sensor',
            body_to_upright_rpy=[math.pi, 0.0, 0.0],
            body_to_base_xyz=[0.0, 0.0, 0.0], stamp_mode='receipt',
            min_height=-1.0, max_height=0.5, min_range=0.35, max_range=12.0)
        self.p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        if self.p['stamp_mode'] not in ('receipt', 'sensor'):
            raise ValueError('stamp_mode must be receipt or sensor')
        self.br = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/nav/odom', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/nav/obstacles', qos_profile_sensor_data)
        self.scan = Subscriber(self, PointCloud2, '/cloud_registered', qos_profile=qos_profile_sensor_data)
        self.odom = Subscriber(self, Odometry, '/Odometry', qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.scan, self.odom], 20, 0.05)
        self.sync.registerCallback(self.receive)
        self.previous = None
        self.previous_stamp = None

    def tf_message(self, parent, child, transform, stamp):
        msg = TransformStamped()
        msg.header = Header(frame_id=parent, stamp=stamp)
        msg.child_frame_id = child
        t, q = msg.transform.translation, msg.transform.rotation
        t.x, t.y, t.z = map(float, transform[:3, 3])
        q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(transform[:3, :3]).as_quat())
        return msg

    def receive(self, scan, odom):
        if (scan.header.frame_id != self.p['odom_frame'] or
            odom.header.frame_id != self.p['odom_frame'] or
            odom.child_frame_id != self.p['body_frame']):
            self.get_logger().error('Unexpected FAST-LIO frames', throttle_duration_sec=5)
            return
        sensor_time = odom.header.stamp.sec + odom.header.stamp.nanosec * 1e-9
        if self.previous_stamp is not None and sensor_time <= self.previous_stamp:
            self.previous = None
            self.previous_stamp = None
            return
        try:
            odom_body = matrix(odom.pose.pose)
            pose = navigation_pose(odom_body, self.p['body_to_upright_rpy'], self.p['body_to_base_xyz'])
            # Sensor frame remains at the current IMU origin, with upright axes.
            sensor = pose.copy()
            sensor[:3, 3] = odom_body[:3, 3]
            xyz = point_cloud2.read_points_numpy(scan, field_names=('x', 'y', 'z'), skip_nans=True)
            xyz = local_points(xyz, sensor)
            distance = np.linalg.norm(xyz[:, :2], axis=1)
            keep = (np.isfinite(xyz).all(axis=1) &
                (xyz[:, 2] >= self.p['min_height']) & (xyz[:, 2] <= self.p['max_height']) &
                (distance >= self.p['min_range']) & (distance <= self.p['max_range']))
            xyz = xyz[keep]
        except (ValueError, KeyError, AssertionError) as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5)
            return
        stamp = self.get_clock().now().to_msg() if self.p['stamp_mode'] == 'receipt' else odom.header.stamp
        base_tf = self.tf_message(self.p['odom_frame'], self.p['base_frame'], pose, stamp)
        sensor_tf = self.tf_message(self.p['base_frame'], self.p['sensor_frame'], np.linalg.inv(pose) @ sensor, stamp)
        self.br.sendTransform([base_tf, sensor_tf])
        out = Odometry()
        out.header = base_tf.header
        out.child_frame_id = self.p['base_frame']
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = map(float, pose[:3, 3])
        out.pose.pose.orientation = base_tf.transform.rotation
        if self.previous is not None:
            velocity = body_velocity(self.previous, pose, sensor_time-self.previous_stamp)
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.angular.z = map(float, velocity)
        self.previous, self.previous_stamp = pose, sensor_time
        self.odom_pub.publish(out)
        self.cloud_pub.publish(xyz_cloud(Header(frame_id=self.p['sensor_frame'], stamp=stamp),xyz))


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
