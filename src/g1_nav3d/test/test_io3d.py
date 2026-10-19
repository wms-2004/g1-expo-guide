"""地图进出格式自测: OctoMap .bt 互转 + Gazebo .world/.sdf 导入。

两个都是"能不能和别人的工具/场景对接"的问题, 所以这里既有**自洽**往返, 也有
拿 octomap 官方工具生成的 .bt 做**互操作**验证(test/fixtures/octomap_one.bt
是 binvox2bt 写的, 里面那个体素的世界坐标是 (0.375, 0.875, 0.625))。

跑法: PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_io3d.py
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.params import load_config                        # noqa: E402
from g1_nav3d.planner3d import plan_path                       # noqa: E402
from g1_nav3d.voxelmap import VoxelMap                         # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
ROBOT, COST = load_config()['robot_model'], load_config()['cost_model']


def test_read_octomap_written_by_octomap_tools():
    """互操作: 读 octomap 自己写的 .bt, 坐标必须和它自己的 bt2vrml 输出一致。"""
    f = os.path.join(HERE, 'fixtures', 'octomap_one.bt')
    vm = VoxelMap.from_octomap(f)
    assert int(vm.grid.sum()) == 1, f'应该只有 1 个体素, 实际 {int(vm.grid.sum())}'
    c = vm.idx_to_world(np.argwhere(vm.grid > 0))
    assert np.allclose(c, [[0.375, 0.875, 0.625]], atol=1e-6), f'坐标不对: {c}'
    assert vm.meta['octomap_res'] == 0.25 and vm.meta['octomap_size'] == 17
    print(f'  ok 读 octomap 官方 .bt: 1 体素 @ {c[0].round(3).tolist()}, '
          f'size={vm.meta["octomap_size"]} 与 octomap 自己的头一致')


def test_octomap_roundtrip_is_exact():
    """自洽: 本包体素图 -> .bt -> 本包体素图, 占据体素的世界坐标必须完全一致。"""
    from g1_nav3d.scenes import Scene
    s = Scene((8.0, 5.0)); s.corridor(-0.1, 5.1); s.box(3.0, 4.0, 1.0, 3.0, 0.6)
    vm = s.voxelmap()
    with tempfile.TemporaryDirectory() as d:
        vm.to_octomap(os.path.join(d, 'm.bt'))
        back = VoxelMap.from_octomap(os.path.join(d, 'm.bt'))
    a = set(map(tuple, np.round(vm.idx_to_world(np.argwhere(vm.grid > 0)), 4).tolist()))
    b = set(map(tuple, np.round(back.idx_to_world(np.argwhere(back.grid > 0)), 4).tolist()))
    assert a == b, f'往返后有 {len(a ^ b)} 个体素对不上 (原始 {len(a)}, 读回 {len(b)})'
    print(f'  ok OctoMap 往返: {len(a)} 个体素世界坐标完全一致')


def test_octomap_header_matches_octomap_convention():
    """文件头必须能被 octomap 的解析器接受: id/size/res/data 且 size=节点数+叶数。"""
    from g1_nav3d.scenes import Scene
    vm = Scene((6.0, 4.0)).voxelmap()
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, 'm.bt')
        info = vm.to_octomap(p)
        head = open(p, 'rb').read(200)
    assert head.startswith(b'# Octomap OcTree binary file\n')
    assert b'\nid OcTree\n' in head and b'\ndata\n' in head
    assert f'size {info["nodes"] + info["leaf_nodes"]}\n'.encode() in head, \
        'size 字段应该等于 树节点数 + 位掩码里的叶节点数(和 octomap size() 同口径)'
    print(f'  ok .bt 头: size={info["nodes"] + info["leaf_nodes"]} '
          f'(节点 {info["nodes"]} + 叶 {info["leaf_nodes"]})')


def test_octomap_prunes_solid_blocks():
    """实心方块必须被剪成一个"大叶"——不然文件会大得没边, 而且说明计数写错了。

    早先按"有几个非空子块"计数(最多 8), 64 格以上的块永远判不成"整块占据",
    只能剪到最细一层; 现在按"子块里有多少个占据叶"逐层上传, 才能剪到 0.8 m/1.6 m。
    """
    from g1_nav3d.voxelmap import OCTOMAP_DEPTH
    res, n = 0.2, 20
    g = np.zeros((n, n, 12), np.uint8)
    g[4:8, 4:8, 4:8] = 1                       # 0.8 m 实心立方(= 4×4×4 体素)
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, 'blk.bt')
        VoxelMap(g, res, [0.0, 0.0, 0.0]).to_octomap(p)
        raw, pos, levels = open(p, 'rb').read(), None, []
        pos = raw.index(b'data\n') + 5
        data, stack = raw[pos:], [(0, 0, 0, 0)]
        q = 0
        while stack:
            L, x, y, z = stack.pop()
            c14, c58 = data[q], data[q + 1]
            q += 2
            kids = []
            for i in range(8):
                b = (c14 >> (2 * i)) & 3 if i < 4 else (c58 >> (2 * (i - 4))) & 3
                if not b:
                    continue
                c = ((x << 1) | (i & 1), (y << 1) | ((i >> 1) & 1), (z << 1) | ((i >> 2) & 1))
                if b == 3:
                    kids.append(c)
                elif b == 2:
                    levels.append(L + 1)
            stack += [(L + 1, *c) for c in reversed(kids)]
    assert levels.count(OCTOMAP_DEPTH - 2) == 1, \
        f'0.8 m 实心块应该剪成 1 个叶节点(层 {OCTOMAP_DEPTH - 2}), 实际叶层分布 {levels}'
    print(f'  ok 剪枝: 0.8 m 实心块 -> 1 个层-{OCTOMAP_DEPTH - 2} 叶节点(共 {len(levels)} 个叶)')


def test_octomap_three_state_with_free_space():
    """三态: 除了占据叶, 还要能写"01/10"里的自由叶(4 -> 2 -> 1), 读回来两者都不能串味。"""
    res, n = 0.2, 20
    g = np.zeros((n, n, 12), np.uint8)
    g[8:10, 8:10, 4:6] = 1                                # 2×2×2 实心(0.4 m 立方)
    free = np.zeros_like(g, bool)
    free[0:10, 0:10, 4:8] = True                          # 另一块已知自由
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, 'three.bt')
        info = VoxelMap(g, res, [0.0, 0.0, 0.0]).to_octomap(p, free=free)
        raw = open(p, 'rb').read()
        head = raw[:raw.index(b'data\n')]
        assert info['free_leaf_nodes'] > 0, '应该写出了自由叶'
        assert f"size {info['nodes'] + info['leaf_nodes'] + info['free_leaf_nodes']}\n".encode() in head
        # 就地数一下 01/10 两种叶(不依赖外部脚本)
        pos = raw.index(b'data\n') + 5
        data, stack, q, n_occ, n_free = raw[pos:], [(0, 0, 0, 0)], 0, 0, 0
        while stack:
            L, x, y, z = stack.pop()
            c14, c58 = data[q], data[q + 1]
            q += 2
            kids = []
            for i in range(8):
                b = (c14 >> (2 * i)) & 3 if i < 4 else (c58 >> (2 * (i - 4))) & 3
                if not b:
                    continue
                c = ((x << 1) | (i & 1), (y << 1) | ((i >> 1) & 1), (z << 1) | ((i >> 2) & 1))
                if b == 3:
                    kids.append(c)
                elif b == 2:
                    n_occ += 1
                else:
                    n_free += 1
            stack += [(L + 1, *c) for c in reversed(kids)]
        assert n_free == info['free_leaf_nodes'] and n_occ == info['leaf_nodes']
        grid = VoxelMap.from_octomap(p).grid
        assert int(grid.sum()) == int(g.sum()), '占据体和自由体不能串味'
    print(f'  ok 三态 OctoMap: 占据叶 {n_occ} + 自由叶 {n_free}, 读回占据 {int(grid.sum())} 格')


def test_map2d_y_flip_detection():
    """自己写的 pcd->pgm 脚本常常"行 0 = 最小 y"(非 ROS 标准), 必须能判出来。

    造一张 20×20 m 的 2D 图: 在 y=15 处画一堵黑墙, 再按两种行序各存一份 + 对应的点云切片,
    检测函数要分别报 standard / flipped。
    """
    import yaml as _yaml
    from PIL import Image
    from g1_nav3d.voxelmap import detect_map2d_y_flip
    res, n = 0.05, 400                     # 20 m
    with tempfile.TemporaryDirectory() as d:
        for tag, row_func in (('std', lambda y: n - 1 - y), ('flip', lambda y: y)):
            img = np.full((n, n), 254, np.uint8)
            img[row_func(int(15 / res)), :] = 0          # y=15 m 处一堵墙
            Image.fromarray(img).save(os.path.join(d, f'm_{tag}.pgm'))
            _yaml.safe_dump(dict(image=f'm_{tag}.pgm', resolution=res, origin=[0.0, 0.0],
                                 negate=0, occupied_thresh=0.65, free_thresh=0.196),
                            open(os.path.join(d, f'm_{tag}.yaml'), 'w'))
            pts = np.column_stack([np.linspace(0.5, 19.5, 200), np.full(200, 15.0),
                                   np.zeros(200)])   # 点云切片正好落在墙上
            flip, score = detect_map2d_y_flip(os.path.join(d, f'm_{tag}.yaml'), pts,
                                              z_band=(-1, 1))
            assert flip == (tag == 'flip'), f'{tag}: 判别错了 {score}'
    print('  ok 2D 图 y 方向自动判别: 标准/翻转两种都能认出来')


def test_can_use_bt_directly_as_the_map():
    """3D 格栅图/OctoMap 是一回事: 导出 .bt 之后要能**直接当规划用的地图**吃进来
    (带 meta 的 sidecar .yaml 一起写, 找平变换不丢)。"""
    from g1_nav3d.params import load_config
    from g1_nav3d.planner3d import build_layers, plan_path
    from g1_nav3d.scenes import Scene
    cfg = load_config()
    s = Scene((14.0, 4.0), height=4.0)
    s.corridor(0.0, 4.0)
    s.box(6.0, 12.0, 0.0, 4.0, 0.8)
    s.stairs(4.8, 0.2, 1.4, 4, 0.2, 0.3)
    vm = s.voxelmap()
    vm.meta['level_transform'] = [[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1]]
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, 'm.bt')
        vm.to_octomap(p)
        assert os.path.isfile(os.path.join(d, 'm.yaml')), '导出 .bt 要顺手写 sidecar yaml'
        back = VoxelMap.load(p)                      # ← 把 .bt 当地图直接吃
        assert 'level_transform' in back.meta, 'sidecar 里的 meta 要读回来'
        assert int(back.grid.sum()) == int(vm.grid.sum())
        lay = build_layers(back, cfg['robot_model'], cfg['cost_model'])
        path, info = plan_path(back, (1.5, 3.0, 0.05), (10.0, 3.0, 0.85),
                               cfg['robot_model'], cfg['cost_model'], layers=lay)
        assert path is not None, f'.bt 当地图应该能直接规划: {info}'
        assert path[:, 2].max() >= 0.75
    print(f'  ok .bt 直接当地图: {int(back.grid.sum())} 格 + meta 带回来, 规划 {info["length"]:.2f} m')


def test_import_gazebo_world():
    """Gazebo .world -> 体素图 -> 能规划: 墙挡住、桩子绕开、15cm 台阶不塌。"""
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, 'mini')
        r = subprocess.run(['/usr/bin/python3', os.path.join(PKG, 'tools', 'import_world.py'),
                            os.path.join(HERE, 'fixtures', 'mini.world'), '--out', out,
                            '--res', '0.1', '--floor-thickness', '0.3'],
                           capture_output=True, text=True)
        assert r.returncode == 0, r.stderr
        vm = VoxelMap.load(out + '.yaml')
        assert vm.res == 0.1 and int(vm.grid.sum()) > 10000
        # 地面(z=0)以上必须有东西(台阶/墙/桩/球), 否则说明栅格化没写进去
        above = vm.grid[:, :, int(round((0.05 - vm.origin[2]) / vm.res)):].sum()
        assert above > 3000, f'地面以上只有 {above} 格, 几何体像是没栅格化上'
        p, info = plan_path(vm, (1.0, 0.5, 0.05), (7.0, 0.5, 0.05), ROBOT, COST)
        assert p is not None, f'房间里应该能规划: {info}'
        assert p[:, 2].max() <= 0.6, '不该爬到墙上去'
        p2, _ = plan_path(vm, (9.0, 0.0, 0.05), (8.0, 0.0, 0.05), ROBOT, COST)   # 墙外
        assert p2 is None, '墙外到墙内应该无解(墙挡住了)'
        print(f'  ok .world 导入: {vm}, 地面以上 {above} 格, 房间内 {info["length"]:.2f} m, 墙外无解')


def main():
    for fn in (test_read_octomap_written_by_octomap_tools, test_octomap_roundtrip_is_exact,
               test_octomap_header_matches_octomap_convention, test_octomap_prunes_solid_blocks,
               test_octomap_three_state_with_free_space, test_map2d_y_flip_detection,
               test_can_use_bt_directly_as_the_map,
               test_import_gazebo_world):
        print(fn.__name__)
        fn()
    print('地图格式(OctoMap/World)自测全部通过')


if __name__ == '__main__':
    main()
