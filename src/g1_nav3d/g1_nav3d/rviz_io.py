"""Frame-correct RViz localization seed, independent from ICP implementation."""
import numpy as np
from scipy.spatial.transform import Rotation


def ground_seed(vmap, xy, yaw, sensor_height, body_roll=np.pi, body_pitch=0.):
    """Return original-map -> inverted IMU body from a leveled ground click."""
    if sensor_height <= 0 or not np.isfinite(sensor_height):
        raise ValueError('Sensor height must be positive and finite')
    if vmap.ground_height is None:
        raise ValueError('Map does not contain identified ground heights')
    xy = np.asarray(xy,float)
    ij = vmap.world_to_idx([*xy,0.])[:2]
    if np.any(ij<0) or np.any(ij>=np.array(vmap.shape[:2])):
        raise ValueError('Initial pose is outside map bounds')
    height = float(vmap.ground_height[tuple(ij)])
    if not np.isfinite(height):
        raise ValueError('Initial pose has no verified ground; choose observed ground')
    level = np.asarray(vmap.meta.get('level_transform',np.eye(4)),float)
    body = np.eye(4)
    body[:3,:3] = Rotation.from_euler('xyz',[body_roll,body_pitch,yaw]).as_matrix()
    body[:3,3] = [*xy,height+sensor_height]
    return np.linalg.inv(level)@body
