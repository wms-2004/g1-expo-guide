"""Frame conversion independent of ROS. All transforms map child into parent."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def matrix(pose):
    q, p = pose.orientation, pose.position
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    result[:3, 3] = [p.x, p.y, p.z]
    if not np.isfinite(result).all():
        raise ValueError('Non-finite pose')
    return result


def navigation_pose(odom_body, body_to_upright_rpy, body_to_base_xyz):
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = Rotation.from_euler('xyz', body_to_upright_rpy).as_matrix()
    extrinsic[:3, 3] = body_to_base_xyz
    full = odom_body @ extrinsic
    yaw = math.atan2(full[1, 0], full[0, 0])
    planar = np.eye(4)
    planar[:3, :3] = Rotation.from_euler('z', yaw).as_matrix()
    planar[:3, 3] = full[:3, 3]
    return planar


def local_points(points, odom_sensor):
    return (points - odom_sensor[:3, 3]) @ odom_sensor[:3, :3]


def body_velocity(previous, current, dt):
    if not 0.001 < dt < 1.0:
        return np.zeros(3)
    delta = current[:2, 3] - previous[:2, 3]
    xy = current[:2, :2].T @ (delta / dt)
    a = math.atan2(previous[1, 0], previous[0, 0])
    b = math.atan2(current[1, 0], current[0, 0])
    return np.array([xy[0], xy[1], math.atan2(math.sin(b-a), math.cos(b-a))/dt])


def healthy(ages, limits):
    return all(math.isfinite(a) and 0 <= a <= limit for a, limit in zip(ages, limits))
