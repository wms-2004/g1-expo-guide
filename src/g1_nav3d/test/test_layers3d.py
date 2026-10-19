"""外部注入层自测: 人工禁行(extra_preblocked) / 人工挖空(extra_free)。

这两层是在线任务约束(RViz 划区、编辑节点、上层任务链)的基础:
  * 该拦的拦住 —— 划一条横跨走廊的禁行区, 路径必须绕; 划满整条走廊必须无解;
  * 该通的放开 —— 把 0.6 m 墙的上半截挖掉, 剩下的 0.15 m 就该能踩过去。

跑法: PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_layers3d.py
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.params import load_config                        # noqa: E402
from g1_nav3d.planner3d import plan_path                       # noqa: E402
from g1_nav3d.scenes import Scene                              # noqa: E402

cfg = load_config()
ROBOT, COST = cfg['robot_model'], cfg['cost_model']
START, GOAL = (1.0, 1.5, 0.05), (11.0, 1.5, 0.05)
LOW_START, LOW_GOAL = (1.0, 0.5, 0.05), (11.0, 0.5, 0.05)   # 贴着走廊下沿走


def _box_mask(vmap, lo, hi):
    """世界坐标 AABB -> 整图 bool 层。"""
    m = np.zeros(vmap.shape, bool)
    i0 = np.clip(np.floor((np.asarray(lo) - vmap.origin) / vmap.res).astype(int), 0, vmap.shape)
    i1 = np.clip(np.ceil((np.asarray(hi) - vmap.origin) / vmap.res).astype(int) + 1, 0, vmap.shape)
    m[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]] = True
    return m


def _wall_scene(h=0.6):
    s = Scene((12.0, 3.0)); s.corridor(0.0, 3.0)
    s.cross_wall(6.0, 0.0, 3.0, h)
    return s.voxelmap()


def _flat_scene():
    s = Scene((12.0, 3.0)); s.corridor(0.0, 3.0)
    return s.voxelmap()


def _sample(path, step=0.05):
    """沿路径按 step 米插值采样(看"线段"有没有穿禁区, 而不只是看路点)。"""
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    t = np.concatenate([[0.0], np.cumsum(seg)])
    s = np.arange(0.0, t[-1] + 1e-9, step)
    return np.stack([np.interp(s, t, path[:, k]) for k in range(3)], 1)


def test_preblocked_can_block_a_corridor():
    vm = _flat_scene()
    p, _ = plan_path(vm, LOW_START, LOW_GOAL, ROBOT, COST)
    assert p is not None, '基准: 平地走廊应该通'
    blk = _box_mask(vm, (5.8, -0.2, 0.0), (6.2, 1.2, 1.6))       # 只堵住 y<1.2 的一半
    p, info = plan_path(vm, LOW_START, LOW_GOAL, ROBOT, COST, extra_preblocked=blk)
    assert p is not None, f'半边禁行不该无解: {info}'
    mid = _sample(p)
    inside = ((mid[:, 0] > 5.8) & (mid[:, 0] < 6.2) &
              (mid[:, 1] > -0.2) & (mid[:, 1] < 1.2) & (mid[:, 2] < 1.6))
    assert not inside.any(), \
        f'路径穿过了禁行区(最近的点 {mid[inside][0].round(2) if inside.any() else None})'
    print(f'  ok 半边禁行: 路径绕开, 长度 {info["length"]:.2f} m(直线 10.00 m)')


def test_preblocked_full_width_is_unsolvable():
    vm = _flat_scene()
    blk = _box_mask(vm, (5.8, -0.2, 0.0), (6.2, 3.2, 1.6))       # 整条走廊堵满
    p, info = plan_path(vm, START, GOAL, ROBOT, COST, extra_preblocked=blk)
    assert p is None, '整条走廊被划禁行, 不该还有解'
    print('  ok 整条禁行: 正确判无解')


def test_extra_free_carves_a_wall():
    vm = _wall_scene(0.6)
    p, info = plan_path(vm, START, GOAL, ROBOT, COST)
    assert p is None, f'60 cm 墙基准应该无解, 实际 {info}'
    carve = _box_mask(vm, (5.9, -0.1, 0.12), (6.1, 3.1, 3.0))    # 把墙上半截"挖掉"
    carve &= vm.grid > 0
    assert carve.any()
    p, info = plan_path(vm, START, GOAL, ROBOT, COST, extra_free=carve)
    assert p is not None, f'挖掉上半截后应该能踩过去: {info}'
    assert p[:, 2].max() >= 0.10, f'应该踩上剩下的矮坎, 实际最高 {p[:, 2].max():.2f}'
    print(f'  ok 挖空层: 0.6 m 墙被挖成矮坎后可通行({info["length"]:.2f} m, z 到 {p[:, 2].max():.2f})')


def test_extra_free_does_not_touch_static_map():
    vm = _wall_scene(0.6)
    before = int(vm.grid.sum())
    carve = _box_mask(vm, (5.9, -0.1, 0.12), (6.1, 3.1, 3.0))
    plan_path(vm, START, GOAL, ROBOT, COST, extra_free=carve)
    assert int(vm.grid.sum()) == before, '注入层不允许改静态地图本身'
    print('  ok 注入层只读: 静态地图体素数不变')


def main():
    for fn in (test_preblocked_can_block_a_corridor, test_preblocked_full_width_is_unsolvable,
               test_extra_free_carves_a_wall, test_extra_free_does_not_touch_static_map):
        print(fn.__name__)
        fn()
    print('外部注入层(禁行/挖空)全部通过')


if __name__ == '__main__':
    main()
