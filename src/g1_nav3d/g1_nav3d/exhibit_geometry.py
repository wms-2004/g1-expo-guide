"""Floor-map geometry for exhibition boards and approach trajectories."""
import numpy as np

from .planner3d import plan_path


def board_clearance(xy, boards, robot_radius):
    """Minimum clearance to the board face or either end support."""
    clearance = float('inf')
    for (a, b), projection in boards:
        axis = b-a
        along = np.clip((xy-a) @ axis / (axis @ axis), 0., 1.)
        face = np.linalg.norm(xy-a-along*axis)-.03
        supports = min(np.linalg.norm(xy-a), np.linalg.norm(xy-b))-projection
        clearance = min(clearance, face-robot_radius, supports-robot_radius)
    return clearance


def board_blocked_mask(vmap, boards, robot_radius):
    """Rasterize thin board faces with larger obstacle footprints at their ends."""
    shape = np.asarray(vmap.shape)
    mask = np.zeros(vmap.shape, dtype=bool)
    radius = robot_radius + vmap.res / np.sqrt(2.)
    for (a, b), projection in boards:
        pad = radius + projection
        start = np.clip(vmap.world_to_idx([*(np.minimum(a, b)-pad), 0.])[:2], 0, shape[:2])
        end = np.clip(vmap.world_to_idx([*(np.maximum(a, b)+pad), 0.])[:2]+1, 0, shape[:2])
        x, y = np.mgrid[start[0]:end[0], start[1]:end[1]]
        xy = vmap.origin[:2] + (np.stack((x, y), axis=-1)+.5)*vmap.res
        axis = b-a
        along = np.clip((xy-a) @ axis / (axis @ axis), 0., 1.)
        face = np.linalg.norm(xy-a-along[..., None]*axis, axis=-1) <= radius+.03
        supports = np.minimum(np.linalg.norm(xy-a, axis=-1),
                              np.linalg.norm(xy-b, axis=-1)) <= pad
        mask[start[0]:end[0], start[1]:end[1], :] |= (face | supports)[..., None]
    return mask


def goal_approach(vmap, pose, goal, robot, cost, options, heading, length):
    """Prefer a checked straight arrival when it can meet the requested yaw."""
    path, info = plan_path(vmap, pose, goal, robot, cost, **options)
    if (path is None or heading is None or length <= 0.
            or np.linalg.norm(pose[:2]-goal[:2]) <= length):
        return path, info
    horizontal = np.linalg.norm(heading[:2])
    if horizontal < 1e-6:
        return path, info
    direction = heading[:2] / horizontal
    start = goal.copy()
    start[:2] -= direction * length
    if vmap.ground_height is not None:
        ij = vmap.world_to_idx(start)[:2]
        if np.any(ij < 0) or np.any(ij >= vmap.ground_height.shape):
            return path, info
        start[2] = vmap.ground_height[tuple(ij)]
    tail, geometry = plan_path(vmap, start, goal, robot, cost, **options)
    if tail is None or geometry.get('route') != 'direct' or len(tail) < 2:
        return path, info
    last = tail[-1, :2]-tail[0, :2]
    error = np.linalg.norm(tail[[0, -1], :2] - np.array([start[:2], goal[:2]]), axis=1)
    if error.max() > min(vmap.res*1.5, .15) or last @ direction < .95*np.linalg.norm(last):
        return path, info
    prefix, geometry = plan_path(vmap, pose, tail[0], robot, cost, **options)
    if prefix is None or len(prefix) < 2 or not np.allclose(prefix[-1], tail[0]):
        return path, info
    incoming = prefix[-1, :2]-prefix[-2, :2]
    if incoming @ direction < .5*np.linalg.norm(incoming):
        return path, info
    extended = geometry['length'] + np.linalg.norm(np.diff(tail, axis=0), axis=1).sum()
    if extended > info['length'] + 1.:
        return path, info
    route = np.vstack((prefix, tail[1:]))
    return route, {**info, 'route': 'straight_approach', 'length': float(extended),
                   'waypoints': len(route)}
