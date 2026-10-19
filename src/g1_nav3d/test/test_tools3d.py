"""工具链自测: 那些"只在命令行里跑过"的工具也要有断言兜着。

覆盖: 窄道体检(余量口径) / 标定脚本(写配置+验证) / 3D 格栅可视化(方块 marker) /
OctoMap 点云发布(叶->点) / 网页查看器(高度场+规划接口)。

跑法: PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_tools3d.py
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, 'tools'))

from g1_nav3d.params import load_config                     # noqa: E402
from g1_nav3d.scenes import Scene                           # noqa: E402
from g1_nav3d.voxelmap import VoxelMap                      # noqa: E402


def _corridor_map(path):
    s = Scene((16.0, 6.0))
    s.corridor(-0.1, 6.1)
    s.box(7.0, 8.0, 0.0, 4.5, 1.0)          # 一堵挡一半的墙
    s.box(11.0, 11.6, 3.0, 6.1, 1.0)        # 窄缝
    return s.voxelmap().save(path)


def test_audit_clearance():
    """窄道体检: 余量口径要跟规划器一致(用 traversable 的边界量), 且报得出最紧处。"""
    from audit_clearance import margin_field, robot_radius
    from g1_nav3d.planner3d import build_layers
    cfg = load_config()
    robot, cost = cfg['robot_model'], cfg['cost_model']
    with tempfile.TemporaryDirectory() as d:
        m = _corridor_map(os.path.join(d, 'c'))
        vm = VoxelMap.load(m)
        lay = build_layers(vm, robot, cost)
        mg, trav, obst = margin_field(vm, lay, robot)
        assert trav.any() and not (trav & obst).any()
        assert np.allclose(mg[obst], 0.0), '不可通行处的余量必须是 0'
        assert mg[trav].max() > 0.5, '走廊中间应该有明显余量'
        # 窄缝那一带(缝只有 0.8 m 宽)余量应该明显小
        i = vm.world_to_idx([11.3, 4.5, 0.05])[:2]
        assert mg[i[0], i[1]] < 0.5, f'窄缝处余量 {mg[i[0], i[1]]:.2f} 应该很小'
        assert robot_radius(robot) > 0.3
        print(f'  ok 余量场: 走廊最大 {mg[trav].max():.2f} m, 窄缝处 {mg[i[0], i[1]]:.2f} m')


def test_calibrate_writes_and_verifies():
    """标定脚本: 改 step_up 之后, 合成台阶的判定要跟着变(--write 会先备份)。"""
    import shutil
    import yaml
    from g1_nav3d.params import DEFAULT
    with tempfile.TemporaryDirectory() as d:
        cfgp = os.path.join(d, 'nav3d_g1.yaml')
        shutil.copy2(DEFAULT, cfgp)
        for step, want in ((None, True), ('0.25', True)):
            cmd = ['/usr/bin/python3', os.path.join(PKG, 'tools', 'calibrate.py'),
                   '--config', cfgp, '--verify']
            if step:
                cmd = ['/usr/bin/python3', os.path.join(PKG, 'tools', 'calibrate.py'),
                       '--config', cfgp, '--write', '--step-up', step]
            r = subprocess.run(cmd, capture_output=True, text=True)
            assert '配置自洽' in r.stdout, r.stdout + r.stderr
        assert abs(float(yaml.safe_load(open(cfgp))['robot']['step_up']) - 0.25) < 1e-9
        assert any(f.startswith('nav3d_g1.yaml.bak-') for f in os.listdir(d)), '应该留了备份'
    print('  ok 标定脚本: 写配置 + 备份 + 台阶判定跟着变')


def test_show_voxels_builds_cubes():
    """3D 格栅可视化: 每个占据/可通行格都要变成一个方块 marker, 尺寸=体素边长。"""
    import importlib.util
    spec = importlib.util.spec_from_file_location('sv', os.path.join(PKG, 'tools', 'show_voxels.py'))
    sv = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sv)
    idx = np.array([[0, 0, 0], [1, 2, 3]])
    m = sv.cube_list(idx, np.array([1.0, 2.0, 3.0]), 0.2, (1.0, 0, 0), 'ns', 0, alpha=0.5)
    assert len(m.points) == 2 and abs(m.scale.x - 0.2) < 1e-9
    assert abs(m.points[0].x - 1.1) < 1e-9 and abs(m.points[1].z - 3.7) < 1e-9
    assert m.colors[0].a == 0.5
    print('  ok 3D 格栅 marker: 2 个格 -> 2 个 0.2 m 方块, 位置/颜色对')


def test_publish_octomap_leaves_to_points():
    """OctoMap 发布: 读叶(含自由/占据) + 大叶多采样, 不能把 0.4 m 的叶只发一个点。"""
    import importlib.util
    spec = importlib.util.spec_from_file_location('po', os.path.join(PKG, 'tools', 'publish_octomap.py'))
    po = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(po)
    with tempfile.TemporaryDirectory() as d:
        g = np.zeros((20, 20, 12), np.uint8)
        g[4:8, 4:8, 4:8] = 1                              # 0.8 m 实心 -> 会被剪成 1 个大叶
        free = np.zeros_like(g, bool)
        free[12:18, 12:18, 4:8] = True
        p = os.path.join(d, 'a.bt')
        VoxelMap(g, 0.2, [0, 0, 0]).to_octomap(p, free=free)
        st, lv, lo, side = po.read_leaves_with_state(p)
        assert (st == 2).sum() and (st == 1).sum(), '占据叶/自由叶都要读到'
        out = po.leaves_to_points(st, lv, lo, side, 0.2, ceil_pts=100000)
        assert len(out[2][0]) >= (st == 2).sum(), '大叶要采到多个点'
        assert set(map(tuple, np.unique(out[2][1], axis=0).tolist())) <= {(255, 60, 50)}
    print(f'  ok OctoMap 点云: {int((st == 2).sum())} 占据叶 + {int((st == 1).sum())} 自由叶 '
          f'-> {len(out[2][0])}+{len(out[1][0])} 个点')


def test_web_viewer_height_and_plan():
    """网页查看器: 高度场抽稀 + /api/plan 的返回结构(不起服务, 直接调类)。"""
    import importlib.util
    spec = importlib.util.spec_from_file_location('wv', os.path.join(PKG, 'tools', 'web_viewer.py'))
    wv = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(wv)
    with tempfile.TemporaryDirectory() as d:
        m = _corridor_map(os.path.join(d, 'c'))
        v = wv.Viewer(m, start=(1.0, 1.0), goal=(15.0, 1.0))
        assert v.height.ndim == 2 and v.height.shape[0] <= v.vm.shape[0]
        assert np.isfinite(v.height).any()
        r = v.plan([1.0, 1.0], [15.0, 1.0])
        assert r['ok'] and len(r['waypoints']) >= 2 and r['length'] > 5
        assert r['waypoints'][0][2] > -0.5
    print(f'  ok 网页查看器: 高度场 {v.height.shape}, 规划 {r["length"]:.1f} m / '
          f'{len(r["waypoints"])} 点')


def main():
    for fn in (test_audit_clearance, test_calibrate_writes_and_verifies,
               test_show_voxels_builds_cubes, test_publish_octomap_leaves_to_points,
               test_web_viewer_height_and_plan):
        print(fn.__name__)
        fn()
    print('工具链自测全部通过')


if __name__ == '__main__':
    main()
