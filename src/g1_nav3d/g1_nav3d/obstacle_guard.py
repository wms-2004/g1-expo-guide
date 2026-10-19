"""Collision distance along the commanded forward arc, in upright body XY."""
import math

import numpy as np


def swept_distances(points, linear, angular, horizon, radius):
    """Exact travel to each point's first circular-footprint intersection.

    A turn scales linear and angular together, so reducing speed preserves this
    geometric arc. Analytic line/circle intersections cannot skip thin objects.
    Rotation in place has no forward sweep; the immediate guard still applies.
    """
    p = np.asarray(points, float).reshape(-1, 2)
    if (not np.isfinite(p).all() or not np.isfinite([linear, angular, horizon, radius]).all()
            or horizon <= 0 or radius <= 0 or linear < 0):
        raise ValueError('Invalid forward collision sweep')
    result = np.full(len(p), np.inf)
    if linear <= 1e-8 or not len(p):
        return result
    curvature = angular/linear
    inside = np.linalg.norm(p,axis=1) <= radius
    if abs(curvature) < 1e-5:
        valid = np.abs(p[:,1]) <= radius
        half = np.sqrt(np.maximum(0.,radius*radius-p[:,1]**2))
        distance = np.maximum(0.,p[:,0]-half)
        valid &= (p[:,0]+half >= 0.) & (distance <= horizon)
    else:
        signed_radius = 1./curvature
        orbit = abs(signed_radius)
        relative = p-[0.,signed_radius]
        norm = np.linalg.norm(relative,axis=1)
        valid = (np.abs(norm-orbit) <= radius) & (norm > 1e-12)
        cosine = (orbit*orbit+norm*norm-radius*radius)/(2.*orbit*np.maximum(norm,1e-12))
        half = np.arccos(np.clip(cosine,-1.,1.))
        phase = np.mod(np.sign(curvature)*np.arctan2(signed_radius*p[:,0],
            signed_radius*(signed_radius-p[:,1])),2.*np.pi)
        distance = np.maximum(0.,phase-half)/abs(curvature)
        valid &= distance <= horizon
    result[valid] = distance[valid]
    result[inside] = 0.
    return result


def braking_cap(distance, deceleration, reaction_time):
    """Maximum speed whose reaction travel + braking distance fits the sweep."""
    if (math.isnan(distance) or distance < 0 or not math.isfinite(deceleration)
            or deceleration <= 0 or not math.isfinite(reaction_time) or reaction_time < 0):
        raise ValueError('Invalid stopping-distance parameters')
    if math.isinf(distance):
        return float('inf')
    latency = deceleration*reaction_time
    return math.sqrt(latency*latency+2.*deceleration*distance)-latency
