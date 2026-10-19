"""ROS-independent SE(3) and Open3D registration operations."""
import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation


def pose_matrix(pose):
    q = pose.orientation
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    t[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    if not np.isfinite(t).all():
        raise ValueError('Non-finite pose')
    return t


def fill_pose(pose, t):
    pose.position.x, pose.position.y, pose.position.z = map(float, t[:3, 3])
    q = Rotation.from_matrix(t[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
    return pose


def cloud(xyz):
    xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
    return o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz[np.isfinite(xyz).all(axis=1)]))


def crop_map(points, map_body, radius, fov):
    local = (points - map_body[:3, 3]) @ map_body[:3, :3]
    keep = np.linalg.norm(local, axis=1) <= radius
    if fov < 2 * np.pi - 1e-6:
        keep &= np.abs(np.arctan2(local[:, 1], local[:, 0])) <= fov / 2
    return cloud(points[keep])


def map_height_mask(points, transform, bounds, padding):
    """Select scan points inside the reference map's supported height range."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    low, high = bounds
    if (not np.isfinite([low, high, padding]).all() or low > high or padding < 0
            or np.shape(transform) != (4, 4) or not np.isfinite(transform).all()):
        raise ValueError('Invalid map height bounds/transform')
    height = points @ transform[2, :3] + transform[2, 3]
    return np.isfinite(points).all(axis=1) & (height >= low-padding) & (height <= high+padding)


def register(scan, target, initial, scan_voxel, map_voxel, distance, iterations,
             scales=(5.0, 1.0)):
    reg = o3d.pipelines.registration
    transform = initial
    if not scales or any(not np.isfinite(s) or s <= 0 for s in scales):
        raise ValueError('ICP scales must be positive and finite')
    for scale in scales:
        source = scan.voxel_down_sample(scan_voxel * scale)
        dest = target.voxel_down_sample(map_voxel * scale)
        if min(len(source.points), len(dest.points)) < 3:
            raise ValueError('Too few points after downsampling')
        result = reg.registration_icp(source, dest, distance * scale, transform,
            reg.TransformationEstimationPointToPoint(),
            reg.ICPConvergenceCriteria(max_iteration=iterations))
        transform = result.transformation
    return result


def filter_correction(previous, candidate, odom_body, alpha, max_xy, max_z, max_angle):
    """Bound map corrections at the current body pose and smooth within SE(3).

    The odom origin can be far from the robot. Limiting its translation alone
    misses jumps caused by rotation; interpolation must use the body position.
    Continuous LIO motion is composed afterwards and is never low-pass filtered.
    """
    if not 0 < alpha <= 1 or any(not np.isfinite(v) or v <= 0 for v in (max_xy, max_z, max_angle)):
        raise ValueError('Invalid correction filter bounds')
    matrices = (candidate, odom_body) if previous is None else (previous, candidate, odom_body)
    for t in matrices:
        if (np.shape(t) != (4, 4) or not np.isfinite(t).all() or
                not np.allclose(t[3], [0, 0, 0, 1], atol=1e-6) or
                not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-4) or
                not np.isclose(np.linalg.det(t[:3, :3]), 1., atol=1e-4)):
            raise ValueError('Invalid rigid correction/odometry transform')
    if previous is None:
        return candidate.copy(), dict(xy=0., z=0., angle=0.)
    current, proposed = previous @ odom_body, candidate @ odom_body
    delta = proposed[:3, 3] - current[:3, 3]
    rotation = Rotation.from_matrix(proposed[:3, :3] @ current[:3, :3].T).as_rotvec()
    step = dict(xy=float(np.linalg.norm(delta[:2])), z=float(abs(delta[2])),
                angle=float(np.linalg.norm(rotation)))
    if step['xy'] > max_xy or step['z'] > max_z or step['angle'] > max_angle:
        raise ValueError(f"ICP correction jump: xy={step['xy']:.3f} m, z={step['z']:.3f} m, "
                         f"angle={np.degrees(step['angle']):.2f} deg")
    filtered = current.copy()
    filtered[:3, 3] += alpha * delta
    filtered[:3, :3] = Rotation.from_rotvec(alpha * rotation).as_matrix() @ current[:3, :3]
    return filtered @ np.linalg.inv(odom_body), step


def planar_initial_body(pose, z, roll, pitch):
    """RViz gives upright planar heading; the actual sensor body may be inverted."""
    t = pose_matrix(pose)
    yaw = np.arctan2(t[1, 0], t[0, 0])
    t[:3, :3] = Rotation.from_euler('xyz', [roll, pitch, yaw]).as_matrix()
    t[2, 3] = z
    return t
