"""Arc-length route tracking and a small, ROS-independent Pure Pursuit controller."""
from dataclasses import dataclass
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def goal_arrival_config(config, goal_xy, *, position_only=False):
    for profile in config.get('oriented_goal_arrival_profiles', ()):
        if (math.dist(goal_xy, profile['position_xy']) <= .001
                and (not position_only or profile.get('apply_in_stop_mode', False))):
            return {**config, **{key: profile[key] for key in (
                'goal_tolerance', 'yaw_tolerance', 'terminal_alignment_position_margin',
                'terminal_yaw_stop_tolerance', 'terminal_alignment_strict_position',
                'terminal_turn_position_limit', 'terminal_lookahead', 'arrival_max_linear')
                if key in profile}}
    return config


class Route:
    def __init__(self, points):
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
            raise ValueError('路径必须包含有限的 XYZ 坐标')
        keep = np.r_[True, np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1) > 1e-8]
        self.points = points[keep].copy()
        self.s = np.r_[0., np.cumsum(np.linalg.norm(np.diff(self.points[:, :2], axis=0), axis=1))]
        self.progress = 0.

    @property
    def length(self):
        return float(self.s[-1])

    def point(self, distance):
        s = float(np.clip(distance, 0., self.length))
        if len(self.points) == 1:
            return self.points[0].copy()
        i = min(int(np.searchsorted(self.s, s, side='right'))-1, len(self.points)-2)
        t = (s-self.s[i]) / (self.s[i+1]-self.s[i])
        return self.points[i] + t*(self.points[i+1]-self.points[i])

    def project(self, xy, search=3., end=None):
        """Advance continuously; a crossing cannot jump to a distant route leg."""
        if len(self.points) == 1:
            return self.progress
        xy = np.asarray(xy, dtype=float)[:2]
        limit = self.length if end is None else min(self.length, float(end))
        self.progress = min(self.progress, limit)
        lo, hi = max(0., self.progress-.25), min(limit, self.progress+search)
        ids = np.flatnonzero((self.s[:-1] <= hi) & (self.s[1:] >= lo))
        a, delta = self.points[ids, :2], np.diff(self.points[:, :2], axis=0)[ids]
        t = np.sum((xy-a)*delta, axis=1) / np.sum(delta*delta, axis=1)
        seg = self.s[ids+1]-self.s[ids]
        t = np.clip(t, np.maximum(0., (lo-self.s[ids])/seg), np.minimum(1., (hi-self.s[ids])/seg))
        distance = np.linalg.norm(a+t[:, None]*delta-xy, axis=1)
        best = int(np.argmin(distance))
        self.progress = max(self.progress, float(self.s[ids[best]]+t[best]*seg[best]))
        return self.progress

    def ahead(self, distance, spacing=.1):
        end = min(self.length, self.progress+distance)
        count = max(2, int(math.ceil((end-self.progress)/spacing))+1)
        return np.array([self.point(s) for s in np.linspace(self.progress, end, count)])

    def remainder(self):
        i = int(np.searchsorted(self.s, self.progress, side='right'))
        return np.vstack([self.point(self.progress), self.points[i:]])


@dataclass(frozen=True)
class Command:
    linear: float = 0.
    angular: float = 0.
    state: str = 'waiting_path'


class PathFollower:
    """Follow -> brake -> align -> settle. Position drift returns to following."""
    def __init__(self, config):
        self.c = config
        profile = config.get('rail_speed_profile')
        self.rail_speed_profile = None
        if profile:
            rails = np.asarray(profile['rails'], dtype=float)
            limits = np.asarray(profile['protection_m'], dtype=float)
            if (rails.ndim != 3 or rails.shape[1:] != (2, 2) or not len(rails)
                    or limits.shape != (len(rails),) or not np.isfinite(rails).all()
                    or not np.isfinite(limits).all() or np.any(limits < 0)):
                raise ValueError('Invalid rail speed profile geometry')
            vectors = rails[:, 1]-rails[:, 0]
            lengths_sq = np.sum(vectors**2,axis=1)
            near_speed, buffer = float(profile['speed']), float(profile['buffer_m'])
            if not (np.all(lengths_sq > 0) and math.isfinite(buffer) and buffer > 0
                    and 0 < near_speed <= config['max_linear']):
                raise ValueError('Invalid rail speed limit')
            self.rail_speed_profile = rails[:, 0], vectors, lengths_sq, limits, near_speed, buffer
        self.reset()

    def reset(self):
        self.route = None
        self.goal = None
        self.goal_yaw = None
        self.mode = 'align'
        self.phase = 'follow'
        self.correcting = False
        self.stable_since = None
        self.turn_best = None
        self.turn_started = False
        self.turn_time = None
        self.phase_since = None
        self.fault_state = 'terminal_turn_unresponsive'

    def set_mode(self, mode):
        if mode not in ('align', 'stop', 'through'):
            raise ValueError('Invalid waypoint policy')
        if mode != self.mode:
            self.mode = mode
            # Policy and Goal arrive on separate ROS topics. A delayed stop
            # policy must still cancel an alignment that has already begun.
            if self.phase not in ('done', 'fault', 'follow'):
                self._stage('follow')

    def set_path(self, points):
        route = Route(points)
        if (self.route is not None and self.route.points.shape == route.points.shape
                and np.allclose(self.route.points, route.points, atol=1e-6, rtol=0)):
            return False  # A heartbeat refreshes freshness, never tracking progress.
        self.route = route
        return True

    def hold(self):
        # A sensor/obstacle pause cannot count as confirmed stationary time.
        self.stable_since = self.turn_best = self.turn_time = None

    def _stable(self, velocity, now, stationary=None):
        stable = (velocity is not None and np.isfinite(velocity).all()
                  and (bool(stationary) if stationary is not None else
                       np.linalg.norm(velocity[:2]) < float(self.c['terminal_settle_speed'])
                       and abs(velocity[2]) < float(self.c['terminal_yaw_settle_speed'])))
        if not stable:
            self.stable_since = None
            return False
        if self.stable_since is None:
            self.stable_since = now
        return now-self.stable_since >= float(self.c['terminal_settle_time'])

    def _stage(self, phase):
        self.phase = phase
        self.phase_since = None
        self.hold()

    def command(self, position, yaw, velocity, now, *, height_ok=True,
                terrain=False, speed_cap=float('inf'), stationary=None, end_distance=None):
        if self.phase in ('done', 'fault'):
            return Command(state='goal_reached' if self.phase == 'done' else self.fault_state)
        if self.route is None or self.goal is None:
            return Command()
        position = np.asarray(position, dtype=float)
        if not np.isfinite(position).all() or not math.isfinite(yaw):
            return Command(state='waiting_tf')
        route = self.route
        c = self.c if self.mode == 'through' else goal_arrival_config(
            self.c, self.goal[:2], position_only=self.mode == 'stop')
        distance = float(np.linalg.norm(self.goal[:2]-position[:2]))
        tolerance = float(c['waypoint_tolerance'] if self.mode == 'through' else c['goal_tolerance'])
        arrived = distance <= tolerance and height_ok
        turn_limit = c.get('terminal_turn_position_limit') if self.mode == 'align' else None
        if (turn_limit is not None and (self.phase == 'align' or self.turn_started)
                and (distance > turn_limit or not height_ok)):
            self.fault_state = 'terminal_drift'
            self._stage('fault')
            return Command(state=self.fault_state)
        if self.phase in ('brake', 'recover', 'settle'):
            if self.phase_since is None:
                self.phase_since = now
            if now-self.phase_since >= float(c.get('terminal_settle_timeout', 10.)):
                self.fault_state = 'terminal_settle_timeout'
                self._stage('fault')
                return Command(state=self.fault_state)
        # Once inside the arrival band, allow normal stepping/body sway during
        # the turn. Reacquiring position at every arrival-boundary crossing
        # chops a real turn into short pulses. Completion uses the configured band.
        hold_position = height_ok and distance <= max(tolerance, float(c['terminal_position_window']))
        lost_position = not hold_position if self.phase in ('brake', 'align') else not arrived
        if self.phase == 'settle' and hold_position and not arrived:
            if not self._stable(velocity, now, stationary):
                return Command(state='settling_goal_yaw')
        if self.phase != 'follow' and lost_position:
            self.correcting = True
            if self.phase != 'recover':
                self._stage('recover')
        if self.phase == 'recover':
            if not self._stable(velocity, now, stationary):
                return Command(state='braking_goal')
            self._stage('follow')
        brake_radius = tolerance
        alignment_margin = c.get('terminal_alignment_position_margin', 0.)
        needs_turn = (self.mode == 'align' and self.goal_yaw is not None
                      and abs(wrap(self.goal_yaw-yaw)) > c['yaw_tolerance'])
        if self.mode == 'align' and self.goal_yaw is not None and alignment_margin > 0:
            # Leave room for stepping drift, provided the planner can reach
            # that far into the arrival band. The final receipt still uses it all.
            endpoint = route.points[-1] if end_distance is None else route.point(end_distance)
            snap_error = float(np.linalg.norm(endpoint[:2]-self.goal[:2]))
            brake_radius = tolerance-alignment_margin
            if c.get('terminal_alignment_strict_position', False):
                if (snap_error+.04 > brake_radius and arrived
                        and self.phase in ('follow', 'brake') and (needs_turn or self.correcting)):
                    self.fault_state = 'terminal_drift'
                    self._stage('fault')
                    return Command(state=self.fault_state)
            else:
                brake_radius = min(tolerance, max(brake_radius, snap_error+.04))
        ready_to_brake = arrived and (distance <= brake_radius or not (self.correcting or needs_turn))
        if self.phase == 'follow' and ready_to_brake:
            if self.mode in ('through', 'stop'):
                self._stage('done')
                return Command(state='goal_reached')
            self._stage('brake')
        if self.phase == 'brake':
            if not self._stable(velocity, now, stationary):
                return Command(state='braking_goal')
            if alignment_margin > 0 and needs_turn and distance > brake_radius:
                self.correcting = True
                self._stage('follow')
            else:
                self._stage('align' if needs_turn else 'settle')
        if self.phase == 'align':
            error = wrap(self.goal_yaw-yaw)
            if abs(error) <= min(c['terminal_yaw_stop_tolerance'], c['yaw_tolerance']):
                self._stage('settle')
            else:
                if self.turn_best is None or self.turn_best-abs(error) >= c['terminal_yaw_progress']:
                    self.turn_best, self.turn_time = abs(error), now
                if now-self.turn_time >= c['terminal_turn_stall_timeout']:
                    self._stage('fault')
                    return Command(state='terminal_turn_unresponsive')
                # The native gait needs a real stepping command, not a tiny P correction.
                speed = min(c['max_angular'], c['terminal_max_angular'])
                self.turn_started = True
                return Command(0., math.copysign(speed, error), 'aligning_goal_yaw')
        if self.phase == 'settle':
            if self._stable(velocity, now, stationary):
                if self.goal_yaw is None or abs(wrap(self.goal_yaw-yaw)) <= c['yaw_tolerance']:
                    self._stage('done')
                    return Command(state='goal_reached')
                if turn_limit is not None and self.turn_started:
                    self.fault_state = 'terminal_turn_unresponsive'
                    self._stage('fault')
                    return Command(state=self.fault_state)
                if alignment_margin > 0 and distance > brake_radius:
                    self.correcting = True
                    self._stage('follow')
                else:
                    self._stage('align')
            return Command(state='settling_goal_yaw')

        route.project(position[:2], search=float(c.get('projection_window', 3.)), end=end_distance)
        look = float(c['terrain_lookahead'] if terrain else c['lookahead'])
        turn_lookahead = c.get('terminal_lookahead')
        if not terrain and turn_lookahead is not None:
            slow_radius = c['arrival_slow_radius']
            blend = float(np.clip(2.-distance/slow_radius, 0., 1.))
            look += blend*(turn_lookahead-look)
        target = route.point(min(route.progress+look, end_distance) if end_distance is not None else route.progress+look)
        dx, dy = target[:2]-position[:2]
        fx, fy = math.cos(yaw)*dx+math.sin(yaw)*dy, -math.sin(yaw)*dx+math.cos(yaw)*dy
        length = math.hypot(fx, fy)
        if length < .02:
            return Command(state='goal_height_mismatch' if not height_ok else 'path_end_unreached')
        heading = math.atan2(fy, fx)
        angular_limit = min(c['max_angular'], c['terrain_max_angular']) if terrain else c['max_angular']
        if abs(heading) > float(c.get('rotate_to_path_angle', 1.2)):
            return Command(0., math.copysign(angular_limit, heading), 'turning_to_path')
        curvature = 2.*fy / max(length*length, .01)
        cap = min(float(c['max_linear']), speed_cap)
        if self.rail_speed_profile is not None:
            near_speed, buffer = self.rail_speed_profile[-2:]
            surplus = self.rail_surplus(position)
            available = max(0., surplus-buffer-c.get('obstacle_reaction_time', .5)*c['max_linear'])
            cap = min(cap, math.sqrt(near_speed**2+2.*c['arrival_deceleration']*available))
        if terrain:
            cap = min(cap, c['terrain_max_linear'])
        if self.correcting:
            cap = min(cap, c['terminal_correction_speed'])
        if self.mode != 'through':
            # Decelerate for the band this approach actually needs. Using the
            # wider receipt tolerance can command zero outside the turn band.
            approach_radius = brake_radius if needs_turn or self.correcting else tolerance
            cap = min(cap, math.sqrt(2.*c['arrival_deceleration']*max(0., distance-.5*approach_radius)))
            if distance < c['arrival_slow_radius']:
                cap = min(cap, c['arrival_max_linear'])
        # Reduce speed for curvature; unlike the old distance gain, lookahead
        # spacing does not prevent reaching the configured straight-line speed.
        linear = min(cap, c['max_linear']*max(.25, math.cos(heading)))
        if abs(curvature) > 1e-6:
            linear = min(linear, angular_limit/abs(curvature))
        angular = float(np.clip(linear*curvature, -angular_limit, angular_limit))
        return Command(max(0., linear), angular,
                       'correcting_goal_position' if self.correcting else 'following')

    def rail_surplus(self, position, indices=None):
        if self.rail_speed_profile is None:
            return float('inf')
        origins, vectors, lengths_sq, limits, _, _ = self.rail_speed_profile
        if indices is not None:
            if not indices:
                return float('inf')
            origins, vectors, lengths_sq, limits = (
                values[indices] for values in (origins, vectors, lengths_sq, limits))
        delta = position[:2]-origins
        along = np.clip((delta*vectors).sum(axis=1)/lengths_sq,0.,1.)
        return float(np.min(np.linalg.norm(delta-along[:, None]*vectors, axis=1)-limits))
