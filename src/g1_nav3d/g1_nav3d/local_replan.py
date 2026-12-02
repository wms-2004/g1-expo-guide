"""Repair the blocked prefix of a route and keep its unblocked remainder."""
import numpy as np

from .planner3d import plan_path


def inflate_dynamic(indices, shape, resolution, robot):
    """Live occupied voxels -> forbidden FOOT voxels using the robot's cylinders.

    A point at torso height must block the foot surface below it. Marking only
    the measured XYZ voxel as preblocked would leave the floor route traversable.
    """
    result = np.zeros(shape, dtype=bool)
    indices = np.asarray(indices, dtype=np.int64).reshape(-1, 3)
    if not len(indices):
        return result
    shape = np.asarray(shape)
    for bottom, top, radius in robot.segments():
        r = int(np.ceil((radius+robot.safety_margin)/resolution))
        for dx in range(-r, r+1):
            for dy in range(-r, r+1):
                if dx*dx+dy*dy > r*r:
                    continue
                xy = indices[:, :2]+[dx, dy]
                valid = ((xy >= 0) & (xy < shape[:2])).all(axis=1)
                for dz in range(max(0, int(np.ceil(bottom/resolution-1e-6))),
                                int(np.ceil(top/resolution))+1):
                    z = indices[:, 2]-dz
                    ok = valid & (z >= 0) & (z < shape[2])
                    result[xy[ok, 0], xy[ok, 1], z[ok]] = True
    return result


def route_hits(route, vmap, blocked, horizon):
    if blocked is None:
        return np.empty(0)
    end = min(route.length, route.progress+horizon)
    ss = np.linspace(route.progress, end, max(2, int(np.ceil((end-route.progress)/(vmap.res*.5)))+1))
    points = np.array([route.point(s) for s in ss])
    idx = vmap.world_to_idx(points)
    ok = ((idx >= 0) & (idx < np.asarray(vmap.shape))).all(axis=1)
    hit = np.ones(len(idx), dtype=bool)
    hit[ok] = blocked[tuple(idx[ok].T)]
    return ss[hit]


def low_obstacle_mask(vmap, points, radius):
    """Project measured low obstacles onto supported foot cells."""
    shape = np.asarray(vmap.shape)
    cells = np.unique(vmap.world_to_idx(points)[:, :2], axis=0)
    cells = cells[((cells >= 0) & (cells < shape[:2])).all(axis=1)]
    result = np.zeros(vmap.shape, dtype=bool)
    r = int(np.ceil(radius / vmap.res))
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            if dx*dx + dy*dy > r*r:
                continue
            xy = cells + [dx, dy]
            xy = xy[((xy >= 0) & (xy < shape[:2])).all(axis=1)]
            z = vmap.ground_height[tuple(xy.T)]
            valid = np.isfinite(z)
            z_idx = np.floor((z[valid] - vmap.origin[2]) / vmap.res).astype(int)
            idx = np.column_stack((xy[valid], z_idx))
            idx = idx[(idx[:, 2] >= 0) & (idx[:, 2] < shape[2])]
            result[tuple(idx.T)] = True
    return result


def repair_route(route, vmap, pose, blocked, free, robot, cost, config):
    """Join the original route beyond the blockage; never return a partial goal."""
    horizon = float(config['local_horizon'])
    hits = route_hits(route, vmap, blocked, horizon)
    if not len(hits):
        return route.remainder(), dict(route='clear')
    first_join = min(route.length, hits[-1]+float(config['rejoin_margin']))
    limit = min(route.length, route.progress+float(config['local_rejoin_distance']))
    candidates = []
    for distance in (first_join, first_join+1., first_join+2., limit):
        if distance > limit+1e-6:
            continue
        i = min(int(np.searchsorted(route.s, distance)), len(route.points)-1)
        if i not in candidates:
            candidates.append(i)
    last = dict(reason='局部窗口内没有可接回的路径')
    for i in candidates:
        target = route.points[i]
        idx = vmap.world_to_idx(target)
        if blocked[tuple(idx)]:
            continue
        path, last = plan_path(vmap, pose, target, robot, cost,
            extra_preblocked=blocked, extra_free=free,
            region_margin=tuple(config['local_region_margin']), max_nodes=config['max_nodes'])
        if path is None:
            continue
        # Nearest-node snapping cannot silently jump over the blockage or join
        # a different floor. Both ends must stay in their requested XY cells.
        if (not np.array_equal(vmap.world_to_idx(path[-1]), idx)
                or np.linalg.norm(path[0, :2]-pose[:2]) > max(.2, 2*vmap.res)):
            last = dict(reason='局部路径端点吸附过远')
            continue
        result = np.vstack([path[:-1], route.points[i:]])
        last.update(route='local_detour', rejoin_index=i, retained_points=len(route.points)-i)
        return result, last
    return None, last
