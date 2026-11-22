from types import SimpleNamespace

import numpy as np
import pytest

from fast_lio_localization.structural_match import StructuralMatch, StructuralReference


def wall(start, end, width=140):
    t, z = np.meshgrid(np.linspace(0, 1, width), np.linspace(.3, 1.65, 15))
    xy = np.asarray(start) + t.reshape(-1, 1) * (np.asarray(end) - start)
    return np.c_[xy, z.ravel()]


def ground(z=(0., 0., 0.)):
    return SimpleNamespace(models=np.c_[np.arange(len(z)), np.zeros(len(z)), z])


def test_distinctive_structures_corroborate_pose_with_unmapped_returns():
    mapped = np.vstack([wall([3., -3.], [3., 4.]), wall([-4., 4.], [3., 4.])])
    live = np.vstack([mapped, wall([-2.4, -2.3], [-2., -2.3], width=24)])
    reference = StructuralReference(mapped, ground())
    result = reference.check(live, np.eye(4), np.eye(4))
    assert result.accepted and result.inlier_fraction < 1.
    wrong_pose = np.eye(4)
    wrong_pose[0, 3] = .35
    assert not reference.check(live, wrong_pose, np.eye(4)).accepted


def test_floor_and_unconstrained_wall_cannot_corroborate_pose():
    mapped = wall([-14., 3.], [14., 3.], width=360)
    reference = StructuralReference(mapped, ground())
    single_wall = mapped[np.abs(mapped[:, 0]) < 8.]
    assert not reference.check(single_wall, np.eye(4), np.eye(4)).accepted
    floor = single_wall.copy()
    floor[:, 2] = 0.
    assert not reference.check(floor, np.eye(4), np.eye(4)).accepted


def test_flat_floor_check_rejects_multi_height_map():
    with pytest.raises(ValueError, match='level mapped floor'):
        StructuralReference(wall([3., -3.], [3., 4.]), ground((-.2, -.1, 0., .5, .7)))


def test_weak_direction_requires_independent_patches_and_a_distinct_fit():
    assert StructuralMatch(300, .94, .09, .03, .03, 5, .018).accepted
    assert not StructuralMatch(300, .94, .09, .03, .03, 4, .018).accepted
    assert not StructuralMatch(300, .94, .09, .03, .03, 5, .009).accepted
