"""Height-aware traversal rules in the levelled map, never in the IMU frame."""
from pathlib import Path

import numpy as np
import yaml


class GroundReference:
    """Load only the 2D support surface; the controller does not need the voxel grid."""
    def __init__(self, ground, origin, res, frame, level=None):
        self.ground = np.asarray(ground, dtype=float)
        self.origin = np.asarray(origin, dtype=float)
        self.res = float(res)
        self.frame = frame
        from .terrain import validate_level_transform
        self.level = validate_level_transform(np.eye(4) if level is None else level)

    @classmethod
    def load(cls, filename):
        path = Path(filename)
        with path.open() as stream:
            cfg = yaml.safe_load(stream)
        with np.load(path.parent / cfg['grid_file'], allow_pickle=False) as data:
            ground = data['ground_height'].copy()
        frame = cfg['frame_id'] + ('_level' if 'level_transform' in cfg.get('meta', {}) else '')
        return cls(ground, cfg['origin'], cfg['resolution'], frame,
                   cfg.get('meta', {}).get('level_transform'))

    def to_level(self, points):
        """Original-map path heights must be measured along gravity, not tilted Z."""
        return np.asarray(points, dtype=float) @ self.level[:3, :3].T + self.level[:3, 3]

    def at(self, xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        finite = np.isfinite(xy).all(axis=1)
        ij = np.floor((np.where(finite[:, None], xy, 0) - self.origin[:2]) / self.res).astype(int)
        valid = finite & (ij >= 0).all(axis=1) & (ij < self.ground.shape).all(axis=1)
        result = np.full(len(xy), np.nan)
        result[valid] = self.ground[ij[valid, 0], ij[valid, 1]]
        return result

    def blocking(self, world, limit, base_xy=None):
        """Check local protrusions and each support transition, never total rise.

        A high platform cannot declare its top harmless: the complete approach
        must have measured support with every individual rise/drop < limit.
        Unknown support and a single tall edge remain blocked.
        """
        world = np.asarray(world, dtype=float).reshape(-1, 3)
        floor = self.at(world[:, :2])
        height = world[:, 2] - floor
        blocked = (~np.isfinite(height)) | (height >= float(limit) - 1e-6)
        if base_xy is not None:
            base_xy = np.asarray(base_xy,float).reshape(2)
            if not np.isfinite(self.at(base_xy)[0]):
                return np.ones(len(world), dtype=bool)
            candidates = np.flatnonzero(~blocked)
            for offset in range(0,len(candidates),256):
                ids = candidates[offset:offset+256]
                delta = world[ids,:2]-base_xy
                count = max(2,int(np.ceil(np.linalg.norm(delta,axis=1).max()/(self.res*.5)))+1)
                xy = base_xy+delta[:,None,:]*np.linspace(0.,1.,count)[None,:,None]
                supports = self.at(xy.reshape(-1,2)).reshape(len(ids),count)
                transitions = np.abs(np.diff(supports,axis=1))
                blocked[ids] |= (~np.isfinite(supports).all(axis=1)) | \
                    (transitions >= float(limit)-1e-6).any(axis=1)
        return blocked
