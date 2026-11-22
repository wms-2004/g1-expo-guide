"""Synchronized scan-to-map ICP, with a bounded background worker."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path
import time
import numpy as np
import open3d as o3d
import rclpy
import signal
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header, String
import json
from message_filters import Subscriber, ApproximateTimeSynchronizer
from .core import pose_matrix, fill_pose, cloud, crop_map, register, planar_initial_body, filter_correction, map_height_mask
from .map_height import HeightProfile,load_policy,cached_profile
from .structural_match import StructuralMatch, StructuralReference


@dataclass(frozen=True)
class RegistrationAssessment:
    fitness: float
    inlier_rmse: float
    transformation: np.ndarray
    initial: np.ndarray
    structure: StructuralMatch


def register_with_validation(source, target, initial, scan_voxel, map_voxel, distance,
                             iterations, scales, threshold, reference, odom_body):
    result = register(source, target, initial, scan_voxel, map_voxel, distance, iterations, scales)
    if (reference is None or not np.isfinite(result.fitness) or result.fitness >= threshold
            or not np.isfinite(result.transformation).all()):
        return result
    structure = reference.check(np.asarray(source.points), result.transformation, odom_body)
    return RegistrationAssessment(result.fitness, result.inlier_rmse, result.transformation,
                                  initial, structure)


class Localizer(Node):
    def __init__(self):
        super().__init__('global_localization')
        defaults = dict(map_path='', map_frame='map', odom_frame='camera_init',
            body_frame='body', scan_topic='/cloud_registered', odom_topic='/Odometry',
            map_voxel=0.15, scan_voxel=0.1, frequency=2.0, max_distance=0.3,
            fitness_threshold=0.95, max_rmse=0.2, crop_radius=50.0,
            fov=6.283185307179586, iterations=20, sync_slop=0.05, max_scan_age=1.0,
            correction_alpha=0.35, max_correction_xy=0.15, max_correction_z=0.10,
            max_correction_angle=0.08726646259971647,
            initial_pose_is_planar=False, initial_z=0.0, initial_roll=0.0, initial_pitch=0.0,
            match_map_height_bounds=False, map_height_padding=0.1, min_height_retained_fraction=0.5,
            ceiling_filter_enabled=False, ceiling_filter_config='', flat_floor_structural_matching=False)
        self.p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        for key in ('map_voxel', 'scan_voxel', 'frequency', 'max_distance',
                    'crop_radius', 'max_scan_age', 'sync_slop', 'max_rmse', 'iterations',
                    'max_correction_xy', 'max_correction_z', 'max_correction_angle'):
            if not np.isfinite(self.p[key]) or self.p[key] <= 0:
                raise ValueError(key + ' must be positive')
        if not 0 < self.p['fov'] <= 2*np.pi or not 0 <= self.p['fitness_threshold'] <= 1:
            raise ValueError('Invalid FOV or fitness threshold')
        if not 0 < self.p['correction_alpha'] <= 1:
            raise ValueError('correction_alpha must be in (0, 1]')
        if (not np.isfinite(self.p['map_height_padding']) or self.p['map_height_padding'] < 0
                or not 0 < self.p['min_height_retained_fraction'] <= 1):
            raise ValueError('Invalid matching height filter')
        path = Path(self.p['map_path']).expanduser()
        if not path.is_file():
            raise ValueError('map_path must name an existing PCD: ' + str(path))
        self.map = o3d.io.read_point_cloud(str(path))
        self.height_profile = None
        if self.p['ceiling_filter_enabled']:
            policy=load_policy(self.p['ceiling_filter_config'] or None)
            if policy['enabled']:
                self.height_profile,_=cached_profile(path,policy)
                xyz=np.asarray(self.map.points)
                if self.height_profile is None:self.height_profile=HeightProfile.fit(xyz,policy)
                keep=self.height_profile.mask(xyz)
                self.map=cloud(xyz[keep])
                self.get_logger().info(f'Ceiling filter: map {len(xyz)} -> {int(keep.sum())}; height above ground {policy["height_above_ground"]}m')
        self.map = cloud(np.asarray(self.map.points)).voxel_down_sample(self.p['map_voxel'])
        if len(self.map.points) < 20:
            raise ValueError('Map is empty or has fewer than 20 valid points')
        self.points = np.asarray(self.map.points)
        self.structural_reference = None
        if self.p['flat_floor_structural_matching']:
            if self.height_profile is None:
                raise ValueError('Flat-floor structural matching requires a mapped ground profile')
            self.structural_reference = StructuralReference(self.points, self.height_profile)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(PointCloud2, '/global_map', latched)
        self.correction_pub = self.create_publisher(Odometry, '/map_to_odom', 1)
        self.submap_pub = self.create_publisher(PointCloud2, '/submap', 1)
        self.preview_pub = self.create_publisher(PointCloud2, '/scan_match_preview', 1)
        self.scan_pub = self.create_publisher(PointCloud2, '/cur_scan_in_map', 1)
        self.status_pub = self.create_publisher(String, '/localization/status', latched)
        header = Header(frame_id=self.p['map_frame'], stamp=self.get_clock().now().to_msg())
        self.map_pub.publish(point_cloud2.create_cloud_xyz32(header, self.points.astype(np.float32)))
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initial_pose, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose_3d',
            lambda msg: self.initial_pose(msg, full_3d=True), 10)
        self.scan_sub = Subscriber(self, PointCloud2, self.p['scan_topic'], qos_profile=qos_profile_sensor_data)
        self.odom_sub = Subscriber(self, Odometry, self.p['odom_topic'], qos_profile=qos_profile_sensor_data)
        self.sync = ApproximateTimeSynchronizer([self.scan_sub, self.odom_sub], 20, self.p['sync_slop'])
        self.sync.registerCallback(self.receive)
        self.latest = None
        self.latest_received = None
        self.latest_seq = 0
        self.last_seq = -1
        self.initial = None
        self.transform = None
        self.generation = 0
        self.last_stamp = None
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.create_timer(1.0 / self.p['frequency'], self.start_match)
        self.create_timer(0.05, self.finish_match)
        self.get_logger().info(f'Loaded {len(self.points)} map points; waiting for /initialpose and synchronized FAST-LIO data')
        self.status('waiting_initial_pose')

    def status(self, state, **details):
        self.status_pub.publish(String(data=json.dumps(dict(state=state, **details))))

    def initial_pose(self, msg, full_3d=False):
        if msg.header.frame_id != self.p['map_frame']:
            self.get_logger().error('Initial pose must be in ' + self.p['map_frame'])
            return
        try:
            self.initial = (planar_initial_body(msg.pose.pose, self.p['initial_z'],
                self.p['initial_roll'], self.p['initial_pitch'])
                if self.p['initial_pose_is_planar'] and not full_3d else pose_matrix(msg.pose.pose))
        except ValueError as exc:
            self.get_logger().error(str(exc))
            return
        self.transform = None
        self.last_stamp = None
        self.last_seq = -1
        self.generation += 1
        self.status('initializing')
        self.get_logger().info(f'Initial pose received: xyz={self.initial[:3, 3].round(3).tolist()}; waiting for matching input')

    def receive(self, scan, odom):
        if scan.header.frame_id != self.p['odom_frame'] or odom.header.frame_id != self.p['odom_frame'] or odom.child_frame_id != self.p['body_frame']:
            self.get_logger().error('Input frames must match configured odom_frame/body_frame', throttle_duration_sec=5.0)
            return
        self.latest = (scan, odom)
        self.latest_received = time.monotonic()
        self.latest_seq += 1

    def start_match(self):
        if self.future is not None:
            return
        if self.latest is None:
            self.get_logger().warning('No synchronized cloud/odometry: check /cloud and /imu publishers and FAST-LIO output', throttle_duration_sec=5.0)
            return
        if self.initial is None:
            self.get_logger().info('Waiting for RViz 2D Pose Estimate (/initialpose)', throttle_duration_sec=5.0)
            return
        if time.monotonic() - self.latest_received > self.p['max_scan_age']:
            self.status('stale_input')
            return
        scan, odom = self.latest
        pair_seq = self.latest_seq
        if pair_seq == self.last_seq:
            return
        stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if age < -0.1 or age > self.p['max_scan_age']:
            # Unitree/Livox clocks can differ from the PC clock by several seconds.
            # ApproximateTimeSynchronizer already established the scan/odom pair;
            # do not discard a live frame solely because its sensor stamp is old.
            self.get_logger().warning(
                f'Sensor timestamp offset={age:.3f}s; using synchronized live frame',
                throttle_duration_sec=5.0)
        self.last_seq = pair_seq
        self.last_stamp = stamp
        try:
            odom_body = pose_matrix(odom.pose.pose)
            # RViz supplies map->body, whereas cloud_registered is already in odom.
            initial = self.transform if self.transform is not None else self.initial @ np.linalg.inv(odom_body)
            arr = point_cloud2.read_points(scan, field_names=('x', 'y', 'z'), skip_nans=True)
            xyz = np.column_stack([arr[k].reshape(-1) for k in ('x', 'y', 'z')])
            total=len(xyz)
            profile=getattr(self,'height_profile',None)
            if profile is not None:
                xyz=xyz[profile.mask(xyz,initial)]
            ceiling_retained=len(xyz)
            if self.p['match_map_height_bounds']:
                keep = map_height_mask(xyz, initial,
                    (self.points[:, 2].min(), self.points[:, 2].max()), self.p['map_height_padding'])
                # A bad initial height must not gain confidence by discarding
                # nearly the entire scan. Keep absolute and relative support.
                if keep.sum() < max(20, len(xyz)*self.p['min_height_retained_fraction']):
                    self.status('outside_map_height', retained=int(keep.sum()), total=len(xyz))
                    return
                xyz = xyz[keep]
            source = cloud(xyz)
            if len(source.points) < 20:
                return
            self.match_input_counts=dict(total=total,ceiling_removed=total-ceiling_retained,used=len(source.points))
            preview = np.asarray(source.points) @ initial[:3, :3].T + initial[:3, 3]
            preview_header = Header(frame_id=self.p['map_frame'], stamp=scan.header.stamp)
            self.preview_pub.publish(point_cloud2.create_cloud_xyz32(preview_header, preview.astype(np.float32)))
            target = crop_map(self.points, initial @ odom_body, self.p['crop_radius'], self.p['fov'])
            self.job = (self.generation, scan.header, odom.header.stamp, source, target,
                        odom_body, self.latest_received)
            # Wide capture range is useful once for initialization. Re-running
            # the 5x search at every correction can hop between coarse cells.
            scales = (5.0, 1.0) if self.transform is None else (2.0, 1.0)
            self.future = self.pool.submit(register_with_validation, source, target, initial.copy(),
                self.p['scan_voxel'], self.p['map_voxel'], self.p['max_distance'], self.p['iterations'], scales,
                self.p['fitness_threshold'], self.structural_reference, odom_body)
        except (ValueError, KeyError, AssertionError) as exc:
            self.get_logger().warning(str(exc))

    def finish_match(self):
        if self.future is None or not self.future.done():
            return
        future, self.future = self.future, None
        generation, scan_header, stamp, source, target, odom_body, received = self.job
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error('ICP failed: ' + str(exc))
            return
        if generation != self.generation:
            return
        if time.monotonic() - received > self.p['max_scan_age']:
            self.status('stale_result')
            return
        structure = getattr(result, 'structure', None)
        structural_fix = structure is not None and structure.accepted
        details = {'structure': asdict(structure)} if structure is not None else {}
        if (not np.isfinite([result.fitness, result.inlier_rmse]).all() or
                (result.fitness < self.p['fitness_threshold'] and not structural_fix) or
                result.inlier_rmse > self.p['max_rmse'] or
                not np.isfinite(result.transformation).all()):
            self.get_logger().warning(f'ICP rejected: fitness={result.fitness:.3f}, RMSE={result.inlier_rmse:.3f}')
            self.status('rejected_quality', fitness=result.fitness, rmse=result.inlier_rmse, **details)
            return
        previous = self.transform
        if structural_fix and previous is None:
            # A structural check can establish a nearby prior, not a large jump
            # from an operator's initial pose.
            previous = result.initial
        try:
            self.transform, step = filter_correction(previous, result.transformation, odom_body,
                self.p['correction_alpha'], self.p['max_correction_xy'], self.p['max_correction_z'],
                self.p['max_correction_angle'])
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=1.0)
            self.status('rejected_jump', reason=str(exc), fitness=result.fitness, rmse=result.inlier_rmse, **details)
            return
        out = Odometry()
        out.header = Header(frame_id=self.p['map_frame'], stamp=stamp)
        out.child_frame_id = self.p['odom_frame']
        fill_pose(out.pose.pose, self.transform)
        self.correction_pub.publish(out)
        self.submap_pub.publish(point_cloud2.create_cloud_xyz32(out.header, np.asarray(target.points).astype(np.float32)))
        header = Header(frame_id=self.p['map_frame'], stamp=scan_header.stamp)
        source.transform(self.transform)
        display=np.asarray(source.points)
        profile=getattr(self,'height_profile',None)
        if profile is not None:display=display[profile.mask(display)]
        self.scan_pub.publish(point_cloud2.create_cloud_xyz32(header, display.astype(np.float32)))
        self.status('accepted', fitness=result.fitness, rmse=result.inlier_rmse, correction_step=step,
                    matching_points=getattr(self,'match_input_counts',{}),
                    method='structure' if structural_fix else 'full_cloud', **details)
        self.get_logger().info(f"ICP accepted: fitness={result.fitness:.3f}, RMSE={result.inlier_rmse:.3f}, "
            f"correction_xy={step['xy']:.3f} m, correction_z={step['z']:.3f} m, "
            f"correction_angle={np.degrees(step['angle']):.2f} deg")

    def destroy_node(self):
        self.pool.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Localizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
