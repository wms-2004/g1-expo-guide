"""Bounded station yaw alignment, independent of navigation route progress."""
import math

from .path_tracking import Command, wrap


def mission_yaws(poses):
    """Validate every quaternion before accepting a mission; zero means unset."""
    result = []
    for pose in poses:
        q = pose.pose.orientation
        values = (q.x,q.y,q.z,q.w)
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Nonfinite waypoint quaternion')
        norm = math.sqrt(sum(v*v for v in values))
        if norm == 0.:
            result.append(None)
            continue
        if not math.isfinite(norm) or norm < 1e-6:
            raise ValueError('Invalid waypoint quaternion norm')
        x,y,z,w = (v/norm for v in values)
        result.append(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    return result


class HeadingAlignment:
    def __init__(self, config):
        self.tolerance = float(config.get('waypoint_yaw_tolerance', math.radians(10)))
        self.max_speed = float(config.get('waypoint_yaw_max_speed', .8))
        self.min_speed = float(config.get('waypoint_yaw_min_speed', .25))
        self.gain = float(config.get('waypoint_yaw_gain', 2.0))
        self.rate_damping = float(config.get('waypoint_yaw_rate_damping', .75))
        self.timeout = float(config.get('waypoint_yaw_timeout', 30.))
        self.stall_timeout = float(config.get('waypoint_yaw_stall_timeout', 6.))
        values = (self.tolerance, self.max_speed, self.min_speed,
                  self.gain, self.timeout, self.stall_timeout)
        if (not all(math.isfinite(v) and v > 0 for v in values)
                or self.tolerance >= math.pi
                or self.min_speed > self.max_speed
                or not math.isfinite(self.rate_damping) or self.rate_damping < 0):
            raise ValueError('Invalid waypoint heading alignment configuration')
        self.reset()

    def reset(self):
        self.started = self.best = self.progress_at = None
        self.ready = False
        self.fault = None
        self.paused_at = None

    def pause(self, now):
        if self.started is not None and self.paused_at is None:
            self.paused_at = now

    def command(self, target, yaw, yaw_rate, now):
        """Accept the tolerance once; only reset() permits another alignment."""
        if self.fault:
            return Command(state=self.fault)
        if not all(math.isfinite(v) for v in (target, yaw, yaw_rate, now)):
            return Command(state='waiting_odometry')
        if self.paused_at is not None:
            duration = max(0.,now-self.paused_at)
            self.started += duration
            self.progress_at += duration
            self.paused_at = None
        if self.ready:
            return None
        error = wrap(target-yaw)
        absolute = abs(error)
        if self.started is None:
            self.started = self.progress_at = now
            self.best = absolute
        if absolute <= self.tolerance:
            self.ready = True
            return None
        if now-self.started >= self.timeout:
            self.fault = 'waypoint_heading_timeout'
            return Command(state=self.fault)
        if absolute < self.best-math.radians(1):
            self.best, self.progress_at = absolute, now
        if now-self.progress_at >= self.stall_timeout:
            self.fault = 'terminal_turn_unresponsive'
            return Command(state=self.fault)
        # Faster commands overcome weak small-angle gait response. When the
        # body is already rotating toward the target, ease off using measured
        # yaw rate so inertia does not carry a fast turn through the target.
        toward_rate = max(0., math.copysign(1., error)*yaw_rate)
        speed = min(self.max_speed, max(self.min_speed,
                    self.gain*absolute-self.rate_damping*toward_rate))
        return Command(0., math.copysign(speed, error), 'aligning_goal_yaw')
