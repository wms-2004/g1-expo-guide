"""Check an ICP pose against distinctive nearby features above the mapped floor."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree


MIN_INLIER_FRACTION = .80
MAX_INLIER_RMSE = .16
MIN_HORIZONTAL_SUPPORT = .06


@dataclass(frozen=True)
class StructuralMatch:
    points: int
    inlier_fraction: float
    inlier_rmse: float
    separation: float
    horizontal_support: float = 0.
    weak_direction_cells: int = 0
    weak_direction_separation: float = 0.

    @property
    def accepted(self):
        directional_support = (self.horizontal_support >= MIN_HORIZONTAL_SUPPORT
                               or (self.weak_direction_cells >= 5
                                   and self.weak_direction_separation >= .014))
        return (self.points >= 160 and self.inlier_fraction >= MIN_INLIER_FRACTION
                and self.inlier_rmse <= MAX_INLIER_RMSE and self.separation >= .014
                and directional_support)


class StructuralReference:
    def __init__(self, reference, ground):
        heights = ground.models[:, 2]
        self.floor = float(np.median(heights))
        if np.mean(np.abs(heights-self.floor) <= .16) < .90:
            raise ValueError('Structural matching requires a predominantly level mapped floor')
        heights = reference[:, 2] - self.floor
        self.tree = cKDTree(reference[(heights >= .22) & (heights <= 1.75)])
        if self.tree.n < 160:
            raise ValueError('Too few mapped above-floor features for structural matching')

    def check(self, scan, transform, odom_body):
        points = np.asarray(scan) @ transform[:3, :3].T + transform[:3, 3]
        center = (transform @ odom_body)[:3, 3]
        radii = np.linalg.norm(points[:, :2] - center[:2], axis=1)
        points = points[(radii >= 1.1) & (radii <= 12.5)]
        heights = points[:, 2] - self.floor
        points = points[(heights >= .22) & (heights <= 1.75)]
        if len(points) < 160:
            return StructuralMatch(len(points), 0., 1., 0.)
        _, keep = np.unique(np.floor(points / .18).astype(np.int32), axis=0, return_index=True)
        points = points[keep]
        if len(points) > 1800:
            points = points[np.linspace(0, len(points)-1, 1800, dtype=int)]
        if len(points) < 160:
            return StructuralMatch(len(points), 0., 1., 0.)

        errors, matches = self.tree.query(points)
        inliers = errors <= .28
        fraction = float(inliers.mean())
        rmse = float(np.sqrt(np.mean(errors[inliers]**2))) if inliers.any() else 1.
        if fraction < MIN_INLIER_FRACTION or rmse > MAX_INLIER_RMSE:
            return StructuralMatch(len(points), fraction, rmse, 0.)

        # A sampled straight wall can appear to penalize small shifts along
        # its tangent because the target points are discrete. Check the
        # direction of nearby surface normals before trusting that penalty.
        sample = np.unique(matches[inliers])
        if len(sample) > 320:
            sample = sample[np.linspace(0, len(sample)-1, 320, dtype=int)]
        _, neighbors = self.tree.query(self.tree.data[sample], k=16)
        patches = self.tree.data[neighbors]
        centered = patches - patches.mean(axis=1, keepdims=True)
        values, vectors = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
        normals = vectors[:, :2, 0]
        planar = (values[:, 1] > .01) & (values[:, 0] < .3 * values[:, 1])
        useful = planar & (np.linalg.norm(normals, axis=1) > .7)
        normals = normals[useful]
        if len(normals) < 30:
            return StructuralMatch(len(points), fraction, rmse, 0.)
        eigenvalues, axes = np.linalg.eigh(normals.T @ normals / len(normals))
        support = float(eigenvalues[0])
        weak = axes[:, 0]
        weak_cells = 0
        weak_separation = 0.
        base_cost = np.minimum(errors, .45).mean()
        if support < MIN_HORIZONTAL_SUPPORT:
            # Count geographically distinct mapped surfaces that constrain the
            # weak direction. Adjacent samples from one patch are one vote.
            anchors = self.tree.data[sample][useful, :2][np.abs(normals @ weak) >= .55]
            if len(anchors):
                tiles = np.floor(anchors / .55).astype(np.int32)
                weak_cells = len(np.unique(tiles, axis=0))
            if weak_cells < 5:
                return StructuralMatch(len(points), fraction, rmse, 0., support, weak_cells)
            along = np.r_[weak * .35, 0.]
            weak_separation = float(min(np.minimum(self.tree.query(points + offset)[0], .45).mean()
                                        for offset in (along, -along)) - base_cost)

        alternatives = []
        for angle in np.arange(8) * np.pi / 4:
            offset = np.array([np.cos(angle), np.sin(angle), 0.]) * .35
            alternatives.append(points + offset)
        for angle in (-.1, .1):
            c, s = np.cos(angle), np.sin(angle)
            rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
            alternatives.append((points-center) @ rotation.T + center)
        best_alternative = min(np.minimum(self.tree.query(q)[0], .45).mean()
                               for q in alternatives)
        return StructuralMatch(len(points), fraction, rmse,
                               float(best_alternative - base_cost), support,
                               weak_cells, weak_separation)
