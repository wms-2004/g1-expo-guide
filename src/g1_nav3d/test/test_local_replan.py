"""Actual voxel planning: body-height obstacles, local repair and route reuse."""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.local_replan import inflate_dynamic, repair_route, route_hits
from g1_nav3d.params import load_config
from g1_nav3d.path_tracking import Route
from g1_nav3d.planner3d import plan_path
from g1_nav3d.scenes import Scene


def scene(width=6.):
    vmap = Scene((14., width), res=.1).voxelmap()
    vmap.ground_height = np.zeros(vmap.shape[:2], np.float32)
    cfg = load_config()
    path, info = plan_path(vmap, [1.05, width/2, 0], [12.05, width/2, 0],
                           cfg['robot_model'], cfg['cost_model'], region_margin=(1.5,))
    assert path is not None, info
    return vmap, cfg, Route(path)


def test_torso_point_blocks_floor_and_local_repair_keeps_full_remainder():
    vmap, cfg, route = scene()
    obstacle = vmap.world_to_idx([[5.05, 3.05, .85]])
    blocked = inflate_dynamic(obstacle, vmap.shape, vmap.res, cfg['robot_model'])
    foot = vmap.world_to_idx([5.05, 3.05, .05])
    assert blocked[tuple(foot)]
    assert len(route_hits(route, vmap, blocked, 6.))
    route.project([2., 3.05])
    result, info = repair_route(route, vmap, [2.05, 3.05, .05], blocked, None,
                               cfg['robot_model'], cfg['cost_model'], cfg['planner'])
    assert result is not None, info
    assert info['route'] == 'local_detour'
    assert info['retained_points'] > 20
    assert np.array_equal(result[-info['retained_points']:], route.points[-info['retained_points']:])
    assert np.max(np.abs(result[:, 1]-3.05)) > .35
    detour = Route(result)
    assert not len(route_hits(detour, vmap, blocked, detour.length))
    assert np.array_equal(result[-1], route.points[-1])


def test_blocked_narrow_corridor_waits_instead_of_publishing_partial_progress():
    vmap, cfg, route = scene(width=1.4)
    indices = vmap.world_to_idx([[5.05, y, .85] for y in np.arange(.05, 1.4, .1)])
    blocked = inflate_dynamic(indices, vmap.shape, vmap.res, cfg['robot_model'])
    result, info = repair_route(route, vmap, [1.05, .75, .05], blocked, None,
                               cfg['robot_model'], cfg['cost_model'], cfg['planner'])
    assert result is None, info
    assert route.points[-1, 0] > 12.
    # A disappearing obstacle restores the route from current progress.
    route.project([3.05, .75])
    remainder, info = repair_route(route, vmap, [3.05, .75, .05],
        np.zeros(vmap.shape, bool), None, cfg['robot_model'], cfg['cost_model'], cfg['planner'])
    assert info['route'] == 'clear'
    assert remainder[0, 0] > 3. and np.array_equal(remainder[-1], route.points[-1])


def test_obstacle_beyond_local_horizon_does_not_rewrite_current_route():
    vmap, cfg, route = scene()
    indices = vmap.world_to_idx([[10.05, 3.05, .85]])
    blocked = inflate_dynamic(indices, vmap.shape, vmap.res, cfg['robot_model'])
    assert not len(route_hits(route, vmap, blocked, 6.))
    assert len(route_hits(route, vmap, blocked, route.length))


def test_repaired_route_can_be_followed_with_a_native_low_speed_deadzone():
    """A simple response model must not stall in the obstacle slowdown band."""
    import math
    from g1_nav3d.path_tracking import PathFollower
    vmap, cfg, route = scene()
    obstacle = np.array([5.05, 3.05, .85])
    blocked = inflate_dynamic(vmap.world_to_idx([obstacle]), vmap.shape, vmap.res, cfg['robot_model'])
    path, info = repair_route(route, vmap, [1.05, 3.05, .05], blocked, None,
        cfg['robot_model'], cfg['cost_model'], cfg['planner'])
    assert path is not None, info
    f = PathFollower(cfg['controller'])
    f.goal, f.mode = route.points[-1], 'stop'
    f.set_path(path)
    position, yaw, velocity = np.array([1.05, 3.05, 1.3]), 0., np.zeros(3)
    closest = float('inf')
    c = cfg['controller']
    for step in range(2000):
        dx, dy = obstacle[:2]-position[:2]
        front, side = math.cos(yaw)*dx+math.sin(yaw)*dy, -math.sin(yaw)*dx+math.cos(yaw)*dy
        distance = front if front > .05 and abs(side) < c['guard_half_width'] else float('inf')
        cap = float('inf') if distance >= c['slow_zone'] else max(0.,
            c['max_linear']*.35*(distance-c['emergency_zone'])/(c['slow_zone']-c['emergency_zone']))
        command = f.command(position, yaw, velocity, step*.05, speed_cap=cap)
        requested = command.linear if command.linear >= .10 else 0.
        velocity[0] += (requested-velocity[0])*.2
        velocity[2] += (command.angular-velocity[2])*.25
        yaw += velocity[2]*.05
        position[:2] += velocity[0]*.05*np.array([math.cos(yaw), math.sin(yaw)])
        closest = min(closest, float(np.linalg.norm(position[:2]-obstacle[:2])))
        if command.state == 'goal_reached':
            break
    assert command.state == 'goal_reached'
    assert closest >= cfg['robot_model'].footprint_radius+cfg['robot_model'].safety_margin
