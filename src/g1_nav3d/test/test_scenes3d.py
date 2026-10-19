"""带真值的复杂地形测试集: 每个场景断言"该通的通、该拦的拦、该怎么走"。

直接跑: PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_scenes3d.py
或 pytest test/test_scenes3d.py
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.params import load_config
from g1_nav3d.planner3d import path_clearance, plan_path
from g1_nav3d.scenes import scene_specs

cfg = load_config()
ROBOT, COST = cfg['robot_model'], cfg['cost_model']


def run_scene(spec):
    """跑一个场景, 返回 (path, info, metrics)。"""
    vmap = spec['build']()
    start = np.asarray(spec['start'], float)
    goal = np.asarray(spec['goal'], float)
    path, info = plan_path(vmap, start, goal, ROBOT, COST)
    m = dict(info=info)
    if path is not None:
        straight = float(np.linalg.norm((goal - start)[:2]))
        from g1_nav3d.planner3d import build_layers
        lay = build_layers(vmap, ROBOT, COST)
        idx = np.clip(vmap.world_to_idx(path), 0, np.asarray(vmap.shape) - 1)
        bad = int((~lay.traversable[idx[:, 0], idx[:, 1], idx[:, 2]]).sum())
        m.update(length=info['length'], straight_ratio=info['length'] / max(1e-6, straight),
                 z_min=float(path[:, 2].min()), z_max=float(path[:, 2].max()),
                 clear=float(path_clearance(path, vmap, ROBOT)), n=int(len(path)),
                 bad_waypoints=bad)
    return path, m


def check(spec):
    path, m = run_scene(spec)
    e, name = spec['expect'], spec['name']
    if not e.get('pass_', True):
        assert path is None, f"{name} 本该无解, 却给出 {len(path)} 点的路径 (长度 {m['length']:.2f} m)"
        return m
    assert path is not None, f"{name} 应该有解, 实际: {m['info']}"
    # 腿式机器人的安全不变量: **每个路点都是安全落脚点**(段间是抬腿动作, 不要求直线可走)
    assert m['bad_waypoints'] == 0, f"{name} 有 {m['bad_waypoints']} 个路点落在不可通行体素上"
    if 'max_z' in e:
        assert m['z_max'] <= e['max_z'] + 1e-6, f"{name} 最高点 {m['z_max']:.2f} 超过真值上限 {e['max_z']}"
    if 'min_z_top' in e:
        assert m['z_max'] >= e['min_z_top'] - 1e-6, f"{name} 没爬到应有高度: {m['z_max']:.2f} < {e['min_z_top']}"
    if 'straight_max' in e:
        assert m['straight_ratio'] <= e['straight_max'], \
            f"{name} 绕远了: 直线比 {m['straight_ratio']:.2f} > {e['straight_max']}"
    if 'straight_min' in e:
        assert m['straight_ratio'] >= e['straight_min'], \
            f"{name} 没有出现应有绕行: 直线比 {m['straight_ratio']:.2f} < {e['straight_min']}"
    if 'min_clear' in e:
        assert m['clear'] >= e['min_clear'], f"{name} 离障不足: {m['clear']:.2f} < {e['min_clear']}"
    for (x0, x1), (y0, y1) in e.get('xy_keep', []):
        sel = (path[:, 0] >= x0) & (path[:, 0] <= x1)
        if not sel.any():
            continue
        ys = path[sel, 1]
        assert ys.min() >= y0 - 1e-6 and ys.max() <= y1 + 1e-6, \
            f'{name} 在 x∈[{x0},{x1}] 里贴边了: y {ys.min():.2f}~{ys.max():.2f} 超出 [{y0},{y1}]'
    for (x0, x1), zmin in e.get('z_keep', []):
        sel = (path[:, 0] >= x0) & (path[:, 0] <= x1)
        if not sel.any():
            continue
        zs = path[sel, 2]
        assert zs.min() >= zmin - 1e-6, \
            f'{name} 在 x∈[{x0},{x1}] 应走 z≥{zmin} 的那一层, 实际最低 {zs.min():.2f}(层走错了)'
    return m


def test_all_scenes():
    for spec in scene_specs():
        check(spec)


def main():
    print(f'{"场景":22s} {"结果":6s} {"长度":>7s} {"直线比":>7s} {"最低":>6s} {"最高":>6s} {"离障":>6s}')
    bad = []
    for spec in scene_specs():
        try:
            m = check(spec)
            tag = '拦住' if spec['expect'].get('pass_', True) is False else '通过'
            print(f'{spec["name"]:22s} {tag:6s} '
                  f'{m.get("length", float("nan")):7.2f} {m.get("straight_ratio", float("nan")):7.2f} '
                  f'{m.get("z_min", float("nan")):6.2f} {m.get("z_max", float("nan")):6.2f} '
                  f'{m.get("clear", float("nan")):6.2f}  {spec["desc"]}')
        except AssertionError as ex:
            bad.append(str(ex))
            print(f'{spec["name"]:22s} ✗ 断言失败: {ex}')
    if bad:
        print(f'\n{len(bad)} 个场景不符合真值')
        raise SystemExit(1)
    print('\n全部场景符合真值: 该通的通、该拦的拦、绕行/爬升到位')


if __name__ == '__main__':
    main()
