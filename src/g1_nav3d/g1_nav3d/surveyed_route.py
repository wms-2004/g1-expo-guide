"""Circular fillets and support checks for surveyed walking routes."""
import math

import numpy as np

from .path_tracking import Route
from .planner3d import _supported_segment, build_layers, crop


def circular_fillet(before, corner, after, trim, spacing=.05):
    """Join two straight tangents with samples of one planar circular arc."""
    before, corner, after = np.asarray([before, corner, after], dtype=float)
    incoming, outgoing = corner-before, after-corner
    a, b = np.linalg.norm(incoming), np.linalg.norm(outgoing)
    if min(a, b, trim) < 1e-6:
        return None
    incoming, outgoing = incoming/a, outgoing/b
    cross = incoming[0]*outgoing[1]-incoming[1]*outgoing[0]
    angle = math.atan2(cross, incoming @ outgoing)
    if not .02 < abs(angle) < math.pi-.02:
        return None
    trim = min(trim, .48*a, .48*b)
    radius = trim / math.tan(abs(angle)*.5)
    start = corner - incoming*trim
    center = start + math.copysign(radius, angle)*np.array([-incoming[1], incoming[0]])
    radial = start-center
    half_count = max(3, math.ceil(radius*abs(angle)/(2.*spacing)))
    phi = np.linspace(0., angle, 2*half_count+1)
    points = center + np.cos(phi[:, None])*radial + np.sin(phi[:, None])*[-radial[1], radial[0]]
    return points, radius


def checked_route(vmap, points, robot, cost, blocked=None, free=None):
    """Recheck every chord against live occupancy and measured ground support."""
    points = np.asarray(points, float)
    lower = points.min(axis=0) - [1., 1., robot.support_depth+.5]
    upper = points.max(axis=0) + [1., 1., robot.body_height+.5]
    sub, slices = crop(vmap, lower, upper, return_slices=True)
    layers = build_layers(sub, robot, cost,
                          extra_preblocked=blocked[slices] if blocked is not None else None,
                          extra_free=free[slices] if free is not None else None)
    segments = []
    for start, end in zip(points[:-1], points[1:]):
        segment = _supported_segment(start, end, layers.traversable, sub.res, sub.origin,
                                     robot, sub.ground_height)
        if segment is None:
            return None
        segments.append(segment)
    if not segments:
        return None
    return np.vstack([segments[0], *(piece[1:] for piece in segments[1:])])


def enter_surveyed_route(vmap, pose, reference, robot, cost, blocked, free):
    """Join near the start, keeping the remainder and its rounded bends."""
    route = Route(reference)
    if route.length < .05:
        return None
    route.project(pose[:2], search=.85)
    entry = route.point(route.progress)
    if np.linalg.norm(entry[:2]-pose[:2]) > .55:
        return None
    tail = route.remainder()
    points = np.vstack((pose, tail))
    if np.linalg.norm(pose[:2]-entry[:2]) < .025:
        points = tail
    return checked_route(vmap, points, robot, cost, blocked, free)
