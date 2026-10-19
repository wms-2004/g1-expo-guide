"""Assemble ordered waypoint legs without dropping checkpoints on a replan."""
from __future__ import annotations

import numpy as np

from .path_tracking import Route


def assemble_mission_route(stations, start_index, pose, plan_leg, *,
                           previous_route=None, previous_ends=None,
                           tolerance=.6, join_tolerance=.2, height_tolerance=.15):
    """Return ``(Route, checkpoint_indices, info)`` or a failed-plan receipt.

    ``plan_leg(start, goal)`` uses the ordinary collision-aware planner.  A
    replan retains the travelled prefix and all completed checkpoint indices,
    then visits every remaining checkpoint in order.  The returned progress is
    the start of the replacement legs, so the retained prefix is never driven
    again.  All coordinates are in the caller's planning frame.
    """
    stations = np.asarray(stations, dtype=float)
    pose = np.asarray(pose, dtype=float)
    if (stations.ndim != 2 or stations.shape[1] != 3 or not 1 <= len(stations) <= 500
            or not np.isfinite(stations).all() or pose.shape != (3,)
            or not np.isfinite(pose).all() or not 0 <= start_index < len(stations)):
        raise ValueError('无效的连续航点或当前航点索引')
    points, ends = [], []

    def append(point):
        point = np.asarray(point, dtype=float)
        if points and np.linalg.norm(point[:2]-points[-1][:2]) <= 1e-8:
            if abs(point[2]-points[-1][2]) > height_tolerance:
                raise ValueError('连续路径包含不允许的原地跨层跳变')
            return
        points.append(point.copy())

    if previous_route is not None and previous_ends is not None:
        if (len(previous_ends) != len(stations)
                or any(type(i) is not int or not 0 <= i < len(previous_route.points)
                       for i in previous_ends)
                or any(a > b for a, b in zip(previous_ends, previous_ends[1:]))
                or previous_ends[-1] != len(previous_route.points)-1):
            raise ValueError('连续航点边界数量不匹配')
        old_progress = previous_route.progress
        if start_index:
            old_progress = max(old_progress, float(previous_route.s[previous_ends[start_index-1]]))
        cut = int(np.searchsorted(previous_route.s, old_progress, side='right'))
        # Completion may be reported after the planner last projected the pose.
        if start_index:
            cut = max(cut, int(previous_ends[start_index-1])+1)
        for point in previous_route.points[:cut]:
            append(point)
        if cut < len(previous_route.points):
            append(previous_route.point(old_progress))
        ends = [int(i) for i in previous_ends[:start_index]]
        if any(i < 0 or i >= len(points) for i in ends):
            raise ValueError('已通过航点的路径边界无效')
    elif start_index:
        raise ValueError('缺少已通过航点的原始路径')

    progress_index = None
    start = pose
    for index in range(start_index, len(stations)):
        path, info = plan_leg(start.copy(), stations[index].copy())
        if path is None:
            return None, None, dict(checkpoint=index, detail=info)
        path = np.asarray(path, dtype=float)
        if (path.ndim != 2 or path.shape[1] != 3 or not len(path)
                or not np.isfinite(path).all()):
            raise ValueError('航点分段规划返回无效路径')
        if (np.linalg.norm(path[0, :2]-start[:2]) > join_tolerance
                or abs(path[0, 2]-start[2]) > height_tolerance):
            return None, None, dict(checkpoint=index, reason='路径起点吸附过远或不在同一支撑层')
        if (np.linalg.norm(path[-1, :2]-stations[index, :2]) > tolerance
                or abs(path[-1, 2]-stations[index, 2]) > height_tolerance):
            return None, None, dict(checkpoint=index, reason='目标吸附过远或不在同一支撑层')
        append(path[0])
        if progress_index is None:
            progress_index = len(points)-1
        for point in path[1:]:
            append(point)
        ends.append(len(points)-1)
        start = path[-1]
    route = Route(np.asarray(points))
    route.progress = float(route.s[progress_index])
    return route, ends, dict(route='ordered_mission', checkpoints=len(stations),
                            replanned_checkpoints=len(stations)-start_index)
