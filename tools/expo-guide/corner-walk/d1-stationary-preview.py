import json
import math
from pathlib import Path
import statistics
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Empty, String

run = Path(sys.argv[1])
sys.path.insert(0, '/home/unitree/nav_ws/src/FAST_LIO_LOCALIZATION')
from fast_lio_localization.map_height import HeightProfile, cached_profile, load_policy
from fast_lio_localization.structural_match import StructuralReference

map_path = run.parent / 'guide-expo-20261121-fixed' / 'localization-expo-a1-a2-candidate.pcd'
policy = load_policy()
profile, _ = cached_profile(map_path, policy)
items = yaml.safe_load((run / 'waypoints-preview.yaml').read_text())['waypoints']
seed = json.loads((run / 'initialpose-01-d1.json').read_text())
review = json.loads((run / 'clearance-review.json').read_text())
rails = np.asarray(review['rails'])
rail_origins = rails[:, 0]
rail_vectors = rails[:, 1] - rails[:, 0]
rail_norm_sq = (rail_vectors**2).sum(axis=1)
rclpy.init()
node = rclpy.create_node('guide_d1_stationary_preflight')
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
state = {'poses':[], 'accepted':0}
planner = node.create_publisher(NavPath, '/nav3d/mission', 10)
cancel = node.create_publisher(Empty, '/nav3d/cancel', 10)

def update_status(msg):
    data = json.loads(msg.data)
    qualified = data['state'] == 'accepted' and (data.get('method') == 'structure' or data['fitness'] >= .95)
    state['accepted'] = state['accepted'] + 1 if qualified else 0
    if data['state'] == 'accepted':
        state['last_accepted'] = data

def xyz(msg):
    points = point_cloud2.read_points(msg, field_names=('x','y','z'), skip_nans=True)
    return np.column_stack([points[key].reshape(-1) for key in ('x','y','z')])

def update_map(msg):
    points = xyz(msg)
    ground = profile if profile is not None else HeightProfile.fit(points, policy)
    state['reference'] = StructuralReference(points, ground)

def update_scan(msg):
    if 'reference' not in state or not state['poses']:
        return
    stamp, x, y, _ = state['poses'][-1]
    if time.monotonic()-stamp > .3:
        return
    body = np.eye(4)
    body[:2,3] = [x,y]
    match = state['reference'].check(xyz(msg), np.eye(4), body)
    state['structure_count'] = state.get('structure_count',0)+1 if match.accepted else 0
    state['independent_structure'] = {'accepted':match.accepted, 'inlier_fraction':match.inlier_fraction,
                                      'horizontal_support':match.horizontal_support, 'separation':match.separation}
    state['structure_time'] = time.monotonic()

def update_pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    state['poses'].append((time.monotonic(), p.x, p.y, math.atan2(2 * (q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
    if len(state['poses']) > 100:
        del state['poses'][0]

def update_plan(msg):
    data = json.loads(msg.data)
    if data.get('stamp') == state.get('stamp') and data.get('points') and data.get('ends'):
        state['plan'] = data

def still_armed_off():
    return (run / 'abort.request').is_file() and state.get('bridge', '').startswith('live disabled')

def steady_pose():
    positions = [(x,y,yaw) for now,x,y,yaw in state['poses'] if time.monotonic() - now <= 3.]
    if len(positions) < 18:
        return None
    x, y, yaw = (statistics.median(axis) for axis in zip(*positions))
    if not all(math.isfinite(v) for v in (x,y,yaw)):
        return None
    if max(math.hypot(a-x,b-y) for a,b,_ in positions) > .12:
        return None
    if math.hypot(x-seed['x'], y-seed['y']) > .75:
        return None
    return [x,y,yaw]

subscriptions = [
    node.create_subscription(String, '/nav/bridge_status', lambda m: state.update(bridge=m.data), qos),
    node.create_subscription(Bool, '/nav/healthy', lambda m: state.update(health=time.monotonic() if m.data else 0.), qos_profile_sensor_data),
    node.create_subscription(Odometry, '/localization', update_pose, qos_profile_sensor_data),
    node.create_subscription(String, '/localization/status', update_status, qos),
    node.create_subscription(String, '/nav3d/mission_plan', update_plan, 10),
    node.create_subscription(PointCloud2, '/global_map', update_map, qos),
    node.create_subscription(PointCloud2, '/cur_scan_in_map', update_scan, 1),
]
sent = False
try:
    deadline = time.monotonic() + 70.
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if (still_armed_off() and
                (state['accepted'] >= 10 or (state.get('structure_count',0) >= 6
                 and time.monotonic()-state['structure_time'] < 1.25))
                and time.monotonic() - state.get('health',0.) < .3
                and planner.get_subscription_count() > 0):
            pose = steady_pose()
            if pose is not None:
                break
    else:
        result = {'state':'not_ready','pose':steady_pose(),'bridge':state.get('bridge'),
                  'independent_structure':state.get('independent_structure'),
                  'last_accepted':state.get('last_accepted'), 'time':time.time()}
        (run / 'd1-stationary-preview.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        raise SystemExit('D1_PREVIEW_NOT_READY: '+json.dumps(result,ensure_ascii=False))
    msg = NavPath()
    msg.header.frame_id = 'map'
    for item in items:
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.pose.position.x, target.pose.position.y, target.pose.position.z = item['position']
        if item.get('orientation'):
            target.pose.orientation.x, target.pose.orientation.y, target.pose.orientation.z, target.pose.orientation.w = item['orientation']
        else:
            target.pose.orientation.w = 1.
        msg.poses.append(target)
    for attempt in range(2):
        msg.header.stamp = node.get_clock().now().to_msg()
        state['stamp'] = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        for target in msg.poses:
            target.header.stamp = msg.header.stamp
        planner.publish(msg)
        sent = True
        deadline = time.monotonic() + 70.
        while time.monotonic() < deadline and 'plan' not in state:
            rclpy.spin_once(node, timeout_sec=.1)
            if not still_armed_off():
                raise SystemExit('D1_PREVIEW_ABORTED: bridge state changed.')
        if 'plan' in state:
            break
    if 'plan' not in state:
        raise SystemExit('D1_PREVIEW_TIMEOUT: the full remaining route was not published.')
    plan = state['plan']
    route = np.asarray(plan['points'], dtype=float)[:, :2]
    ends = plan['ends']
    if len(ends) != len(items) or any(i < 0 or i >= len(route) for i in ends):
        raise SystemExit('D1_PREVIEW_INVALID: missing waypoint endpoints.')
    endpoint_errors = np.linalg.norm(route[ends] - np.asarray([item['position'][:2] for item in items]), axis=1)
    sampled = [route[0]]
    for a,b in zip(route[:-1], route[1:]):
        n = max(1, math.ceil(np.linalg.norm(b-a)/.05))
        sampled.extend(a+(b-a)*i/n for i in range(1,n+1))
    delta = np.asarray(sampled)[:, None, :] - rail_origins
    closest = np.clip((delta * rail_vectors).sum(axis=2) / rail_norm_sq, 0., 1.)
    clearance = float(np.min(np.linalg.norm(delta - closest[:, :, None] * rail_vectors, axis=2) - np.asarray(review['per_rail_center_guard_m'])))
    phase_pose = steady_pose()
    threshold = 0.0
    route_start_error = math.dist(route[0], pose[:2])
    turn_limits = json.loads((run/'offline-route.json').read_text())['turn_clearance']
    turn_config = yaml.safe_load((run/'nav3d-live.yaml').read_text())['controller']
    limits = np.asarray(review['per_rail_center_guard_m'])
    turn_checks = {}
    for item, endpoint_error in zip(items, endpoint_errors):
        if item['orientation'] is None:
            continue
        name = item['name'].split()[0]
        if name == 'S':
            qx,qy,qz,qw = item['orientation']
            yaw_target = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
            start_yaw = phase_pose[2] if phase_pose is not None else pose[2]
            delta_yaw = math.atan2(math.sin(start_yaw-yaw_target),math.cos(start_yaw-yaw_target))
            turn_checks[name] = dict(yaw_error_deg=round(math.degrees(abs(delta_yaw)),2),
                                     accepted=abs(delta_yaw)<=math.radians(35))
            continue
        center = np.asarray(item['position'][:2])
        profile = next((item for item in turn_config['oriented_goal_arrival_profiles']
                        if math.dist(item['position_xy'],center)<=.001), {})
        radius = (profile.get('goal_tolerance',turn_config['goal_tolerance'])
                  -profile.get('terminal_alignment_position_margin',
                               turn_config['terminal_alignment_position_margin']))
        delta = center - rail_origins
        fraction = np.clip((delta*rail_vectors).sum(1)/rail_norm_sq,0.,1.)
        surplus = float((np.linalg.norm(delta-fraction[:,None]*rail_vectors,axis=1)-limits).min())
        allowance = turn_limits[name]['drift_allowance_m']
        reserve = surplus-radius-allowance
        turn_checks[name] = dict(turn_radius_m=radius, reserve_m=round(reserve,3),
                                 accepted=reserve>=-1e-6 and float(endpoint_error)+.04<=radius)
    result = {
        'state':'ok' if (clearance >= threshold and np.max(endpoint_errors)<=.70
                        and route_start_error <= .20 and phase_pose is not None and np.isfinite(route).all()
                        and all(item['accepted'] for item in turn_checks.values())) else 'rejected',
        'turn_clearance':turn_checks,
        'stations':[item['name'].split()[0] for item in items],
        'min_guard_surplus_m':round(clearance,3), 'limit_m':threshold,
        'route_length_m':round(float(np.linalg.norm(np.diff(route,axis=0),axis=1).sum()),3),
        'route_start_error_m':round(route_start_error,3), 'endpoint_errors_m':endpoint_errors.round(3).tolist(),
        'pose_xy':phase_pose[:2] if phase_pose else pose[:2], 'yaw':phase_pose[2] if phase_pose else pose[2],
        'last_accepted':state.get('last_accepted'), 'bridge':state['bridge'], 'time':time.time(),
        'independent_structure':state.get('independent_structure'),
    }
    (run / 'd1-stationary-preview.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print('D1_PREVIEW_'+result['state'].upper(),json.dumps(result,ensure_ascii=False),flush=True)
    if result['state'] != 'ok':
        raise SystemExit(1)
finally:
    if sent:
        cancel.publish(Empty())
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=.05)
    node.destroy_node()
    rclpy.shutdown()
