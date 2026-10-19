"""Final command watchdog, shared by controller and recovery commands."""
import math
import time
import signal
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from .geometry import healthy


class Gate(Node):
    def __init__(self):
        super().__init__('velocity_gate')
        self.limits = [self.declare_parameter(k, v).value for k, v in
            [('command_timeout', 0.4), ('odometry_timeout', 0.6),
             ('cloud_timeout', 0.6), ('localization_timeout', 6.0)]]
        self.max_v = self.declare_parameter('max_linear_velocity', 0.3).value
        self.max_w = self.declare_parameter('max_angular_velocity', 0.6).value
        if any(not math.isfinite(v) or v <= 0 for v in self.limits+[self.max_v, self.max_w]):
            raise ValueError('Timeouts and velocity bounds must be positive and finite')
        self.times = [-math.inf]*4
        self.command = Twist()
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(Bool, '/nav/healthy', 10)
        self.create_subscription(Twist, '/nav/cmd_vel_smoothed', self.receive_command, 10)
        self.create_subscription(Odometry, '/nav/odom', lambda m: self.touch(1), 10)
        self.create_subscription(PointCloud2, '/nav/obstacles', lambda m: self.touch(2), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/map_to_odom', self.correction, 1)
        for topic in ('/initialpose', '/initialpose_3d'):
            self.create_subscription(PoseWithCovarianceStamped, topic, self.reset, 10)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def touch(self, index):
        self.times[index] = time.monotonic()

    def reset(self, msg):
        self.times[3] = -math.inf

    def correction(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if (msg.header.frame_id == 'map' and msg.child_frame_id == 'camera_init' and
            all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)) and
            abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) < 0.01):
            self.touch(3)

    def receive_command(self, msg):
        if all(math.isfinite(v) for v in (msg.linear.x, msg.linear.y, msg.angular.z)):
            self.command = msg
            self.touch(0)
        else:
            self.times[0] = -math.inf

    def tick(self):
        ok = healthy([time.monotonic()-t for t in self.times], self.limits)
        out = Twist()
        if ok:
            out.linear.x = max(-self.max_v, min(self.max_v, self.command.linear.x))
            # Default navigation model has no lateral motion.
            out.angular.z = max(-self.max_w, min(self.max_w, self.command.angular.z))
        self.pub.publish(out)
        self.status.publish(Bool(data=ok))


def main():
    rclpy.init()
    node = Gate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
