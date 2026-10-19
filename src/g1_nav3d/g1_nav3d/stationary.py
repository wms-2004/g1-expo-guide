"""Confirm standing from a bounded window of uncorrected odometry.

FAST-LIO's differentiated body pose contains normal standing sway.  A single
velocity spike must not restart an otherwise stationary stop indefinitely.
This observer keeps the existing velocity bounds, applies them to a complete
time window, and independently bounds pose excursion and directed motion.
Use odom-frame poses here: a map/ICP correction is not physical motion.
"""
from collections import deque
from dataclasses import dataclass
import math


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass(frozen=True)
class _Sample:
    stamp: float
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float


class StationaryObserver:
    """A conservative standing check; ``stamp`` and ``now`` use one clock.

    Call ``add`` once per fresh odometry message, with its XY/yaw before ICP
    correction and its body-frame velocity.  Receipt monotonic time is suitable
    for ``stamp``.  Supplying ``source_stamp`` additionally rejects repeated or
    backwards sensor timestamps.  Clear evidence with ``reset`` when a goal,
    command, sensor pause, or localization reset invalidates a previous stop.

    ``stable`` needs a full window, bounds time-weighted signed velocity and
    net pose speed, and rejects excessive sway or sustained directed drift.
    The latter prevents a slow walk from appearing stationary merely because
    it lies below the instantaneous velocity limit.  Oscillatory body sway can
    pass only while the whole observed pose remains in a small bounded region.
    """
    def __init__(self, *, speed_limit=.06, yaw_rate_limit=.08, window=1.,
                 freshness=.6, max_gap=.3, min_samples=5,
                 position_sway=.04, yaw_sway=.07,
                 directed_distance=.012, directed_angle=.02,
                 direction_coherence=.8, reset_distance=.15, reset_angle=.3):
        positive = (speed_limit, yaw_rate_limit, window, freshness, max_gap,
                    position_sway, yaw_sway, directed_distance, directed_angle,
                    reset_distance, reset_angle)
        if any(not math.isfinite(v) or v <= 0 for v in positive):
            raise ValueError('Stationary bounds must be positive and finite')
        if not 0 < direction_coherence <= 1 or min_samples < 3:
            raise ValueError('Invalid stationary evidence bounds')
        self.speed_limit, self.yaw_rate_limit = speed_limit, yaw_rate_limit
        self.window, self.freshness, self.max_gap = window, freshness, max_gap
        self.min_samples = min_samples
        self.position_sway, self.yaw_sway = position_sway, yaw_sway
        self.directed_distance, self.directed_angle = directed_distance, directed_angle
        self.direction_coherence = direction_coherence
        self.reset_distance, self.reset_angle = reset_distance, reset_angle
        self.reset()

    def reset(self):
        self.samples = deque()
        self._source_stamp = None
        self.reason = 'waiting_stationary_window'

    def add(self, stamp, position, yaw, velocity, *, source_stamp=None):
        """Record an observation; return false if it invalidates past evidence."""
        try:
            x, y = float(position[0]), float(position[1])
            vx, vy, wz = map(float, velocity)
            stamp, yaw = float(stamp), float(yaw)
            values = (stamp, x, y, yaw, vx, vy, wz)
            if (not all(math.isfinite(v) for v in values)
                    or source_stamp is not None and not math.isfinite(source_stamp)):
                raise ValueError('Non-finite odometry')
        except (TypeError, ValueError, IndexError, OverflowError):
            self.reset()
            self.reason = 'invalid_odometry'
            return False
        if (source_stamp is not None and self._source_stamp is not None
                and source_stamp <= self._source_stamp):
            self.reset()
            self.reason = 'odometry_time_reset'
            return False
        restarted = False
        if self.samples:
            previous = self.samples[-1]
            dt = stamp-previous.stamp
            if dt <= 0:
                self.reset()
                self.reason = 'odometry_time_reset'
                return False
            delta_yaw = _wrap(yaw-previous.yaw)
            if (dt > self.max_gap or math.hypot(x-previous.x, y-previous.y) > self.reset_distance
                    or abs(delta_yaw) > self.reset_angle):
                self.reset()
                restarted = True
            else:
                yaw = previous.yaw+delta_yaw
        self._source_stamp = source_stamp
        self.samples.append(_Sample(stamp, x, y, yaw, vx, vy, wz))
        # Keep one sample before the window boundary for exact interpolation.
        while len(self.samples) > 2 and self.samples[1].stamp <= stamp-self.window:
            self.samples.popleft()
        self.reason = 'waiting_stationary_window'
        return not restarted

    def stable(self, now):
        if not math.isfinite(now) or not self.samples:
            self.reason = 'waiting_stationary_window'
            return False
        if now < self.samples[-1].stamp or now-self.samples[-1].stamp > self.freshness:
            self.reset()
            self.reason = 'odometry_stale'
            return False
        rows = list(self.samples)
        duration = rows[-1].stamp-rows[0].stamp
        if len(rows) < self.min_samples or duration+1e-9 < self.window:
            self.reason = 'waiting_stationary_window'
            return False
        cutoff = rows[-1].stamp-self.window
        if rows[0].stamp < cutoff:
            a, b = rows[:2]
            ratio = (cutoff-a.stamp)/(b.stamp-a.stamp)
            rows[0] = _Sample(cutoff, *(getattr(a, field)+ratio*(getattr(b, field)-getattr(a, field))
                                      for field in ('x', 'y', 'yaw', 'vx', 'vy', 'wz')))
        duration = rows[-1].stamp-rows[0].stamp
        integrals = [0., 0., 0.]
        travelled = rotated = 0.
        for a, b in zip(rows, rows[1:]):
            dt = b.stamp-a.stamp
            # XY velocities are expressed in the moving body frame. Rotate
            # each sample into the common odom frame before averaging.
            for row in (a, b):
                co, si = math.cos(row.yaw), math.sin(row.yaw)
                integrals[0] += .5*dt*(co*row.vx-si*row.vy)
                integrals[1] += .5*dt*(si*row.vx+co*row.vy)
                integrals[2] += .5*dt*row.wz
            travelled += math.hypot(b.x-a.x, b.y-a.y)
            rotated += abs(b.yaw-a.yaw)
        net_distance = math.hypot(rows[-1].x-rows[0].x, rows[-1].y-rows[0].y)
        net_angle = abs(rows[-1].yaw-rows[0].yaw)
        if (math.hypot(*integrals[:2])/duration >= self.speed_limit
                or abs(integrals[2])/duration >= self.yaw_rate_limit
                or net_distance/duration >= self.speed_limit
                or net_angle/duration >= self.yaw_rate_limit):
            self.reason = 'moving'
            return False
        # Pairwise XY extent avoids accepting a large diagonal sway that is
        # individually small on each axis. A window has about 10--20 samples.
        extent = max(math.hypot(a.x-b.x, a.y-b.y) for a in rows for b in rows)
        yaw_extent = max(row.yaw for row in rows)-min(row.yaw for row in rows)
        if extent > self.position_sway or yaw_extent > self.yaw_sway:
            self.reason = 'pose_sway_excessive'
            return False
        if ((net_distance >= self.directed_distance
             and net_distance >= self.direction_coherence*travelled)
                or (net_angle >= self.directed_angle
                    and net_angle >= self.direction_coherence*rotated)):
            self.reason = 'directed_motion'
            return False
        self.reason = 'stationary'
        return True
