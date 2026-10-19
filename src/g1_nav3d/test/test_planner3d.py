"""3D 规划核心的语义测试。

覆盖: 平地能走 / 矮障碍跨过去 / 高墙过不去 / 矮天花板钻不过去(人型圆柱机体) /
窄缝过不去(人型) / preblocked 不出现"顺墙爬"。

直接跑: /usr/bin/python3 test_planner3d.py   或在包根目录 pytest test/
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.planner3d import CostModel, RobotModel, build_layers, path_clearance, plan_path
from g1_nav3d.scenes import corridor_with_gap, corridor_with_obstacle, corridor_with_overhang, flat_room

G1 = RobotModel(safety_margin=0.05, step_up=0.15, step_down=0.20, step_reach=0.50, edge_margin=0.25,
                support_xy_radius=0.10, support_depth=0.20, foot_clearance=0.10,
                body_height=1.35,
                body_segments=((0.10, 0.35, 0.12),      # 小腿 + 脚掌(细)
                               (0.35, 1.05, 0.32),      # 躯干 + 手臂
                               (1.05, 1.35, 0.25)))     # 头 + 肩
DOG = RobotModel(footprint_radius=0.20, body_height=0.40, safety_margin=0.05,
                 step_up=0.20, step_down=0.30, support_xy_radius=0.10, support_depth=0.20)


def _plan(m, start, goal, robot=G1):
    return plan_path(m, start, goal, robot, CostModel())


def test_flat_room_path_straight_and_safe():
    m = flat_room()
    path, info = _plan(m, (1.0, 1.5, 0.0), (9.0, 6.5, 0.0))
    assert path is not None, info
    straight = np.hypot(9.0 - 1.0, 6.5 - 1.5)
    assert info['length'] < straight * 1.15, info
    assert np.ptp(path[:, 2]) < 0.2, path[:, 2]
    assert path_clearance(path, m, G1) > 0.3


def test_low_obstacle_is_stepped_over():
    m = corridor_with_obstacle(0.10)
    path, info = _plan(m, (1.0, 1.5, 0.0), (11.0, 1.5, 0.0))
    assert path is not None, info
    assert path[:, 2].max() > 0.05, path[:, 2].max()
    assert np.ptp(path[:, 2]) < 0.35


def test_tall_wall_blocks():
    m = corridor_with_obstacle(0.60)
    path, info = _plan(m, (1.0, 1.5, 0.0), (11.0, 1.5, 0.0))
    assert path is None, f'不应该有路, 却给出 {len(path)} 点: {info}'


def test_low_ceiling_blocks_humanoid_but_not_dog():
    m = corridor_with_overhang(1.00)
    path_g1, info_g1 = _plan(m, (1.0, 1.5, 0.0), (11.0, 1.5, 0.0), G1)
    assert path_g1 is None, f'G1 高 1.2m 不该钻 1.0m 的洞: {info_g1}'
    path_dog, info_dog = _plan(m, (1.0, 1.5, 0.0), (11.0, 1.5, 0.0), DOG)
    assert path_dog is not None, info_dog


def test_narrow_gap_blocks_humanoid_but_not_dog():
    m = corridor_with_gap(0.70)          # G1 最粗一段 0.37m 半径 -> 需要 0.74m
    path_g1, info_g1 = _plan(m, (1.0, 1.5, 0.0), (11.0, 1.5, 0.0), G1)
    assert path_g1 is None, f'G1 机体 0.74m 不该挤 0.7m 的缝: {info_g1}'
    path_dog, info_dog = _plan(m, (1.0, 1.5, 0.0), (11.0, 1.5, 0.0), DOG)
    assert path_dog is not None, info_dog


def test_preblocked_layer_is_consistent():
    m = corridor_with_obstacle(1.00)
    lay = build_layers(m, G1, CostModel())
    assert lay.preblocked.any(), '没有生成任何 preblocked 单元'
    assert not (lay.traversable & lay.preblocked).any(), 'traversable 与 preblocked 不该重叠'
    assert lay.traversable.any() and lay.standable.any()


def main():
    for name, fn in sorted(globals().items()):
        if name.startswith('test_') and callable(fn):
            fn()
            print(f'  ok  {name}')
    print('全部通过')


if __name__ == '__main__':
    main()
