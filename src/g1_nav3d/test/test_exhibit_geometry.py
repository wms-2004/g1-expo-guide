"""A typical low board foot must not turn the entire board into a wide strip."""
import numpy as np

from g1_nav3d.exhibit_geometry import board_blocked_mask, board_clearance
from g1_nav3d.local_replan import low_obstacle_mask
from g1_nav3d.voxelmap import VoxelMap


def test_board_face_and_supports_have_different_clearance():
    vmap = VoxelMap(np.zeros((70, 30, 20), np.uint8), .10, [-1., -1., -1.])
    board = (np.array([[1., 0.], [4., 0.]]), .25)
    locations = np.array([[1., .60, 0.], [2.5, .60, 0.], [4., .60, 0.]])
    mask = board_blocked_mask(vmap, [board], .40)
    assert mask[tuple(vmap.world_to_idx(locations).T)].tolist() == [True, False, True]
    assert [board_clearance(p[:2], [board], .4) < 0 for p in locations] == [True, False, True]


def test_low_depth_obstacle_blocks_supported_ground_near_its_footprint():
    ground = np.zeros((40, 40), np.float32)
    ground[20, 23] = np.nan
    vmap = VoxelMap(np.zeros((40, 40, 20), np.uint8), .10, [-2., -2., -1.],
                    ground_height=ground)
    mask = low_obstacle_mask(vmap, np.array([[.05, .05, .22]]), .4)
    assert mask[20, 20, 10]
    assert mask[20, 22, 10]
    assert not mask[20, 23, 10]
    assert not mask[20, 20, 12]
    assert not mask[20, 28, 10]
