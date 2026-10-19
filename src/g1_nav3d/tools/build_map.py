#!/usr/bin/env python3
"""PCD 点云 -> 3D 体素格栅(map.npz + map.yaml), 供 g1_nav3d 规划使用。

用法:
  /usr/bin/python3 tools/build_map.py 地图.pcd --out ~/maps/xxx --res 0.1
"""
import argparse
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.voxelmap import (VoxelMap, floor_height_grid, level_transform,
                               paint_floor_from_map, read_pcd, voxelmap_from_2d)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pcd', nargs='?', help='PCD 点云; 也可改用 --from-2d-map')
    ap.add_argument('--out', required=True, help='输出前缀(不带扩展名)')
    ap.add_argument('--res', type=float, default=None,
                    help='体素边长 m(默认 0.1; --from-octomap 时不填就用 .bt 自己的分辨率)')
    ap.add_argument('--z-min', type=float, default=None, help='只保留该高度以上(默认取最低点)')
    ap.add_argument('--z-max', type=float, default=None, help='只保留该高度以下')
    ap.add_argument('--z-margin', type=float, default=0.3)
    ap.add_argument('--pad-xy', type=float, default=0.5)
    ap.add_argument('--frame-id', default='map')
    ap.add_argument('--floor-from-map', help='同源 2D 占据图 yaml(白=可走), 给稀疏点云补连续地板')
    ap.add_argument('--floor-z', type=float, help='地板面在 PCD 坐标系的高度(配 --floor-from-map)')
    ap.add_argument('--floor-thickness', type=float, default=0.3)
    ap.add_argument('--floor-only-observed', type=float, default=None, metavar='R',
                    help='只把地板铺在"点云真看过"的区域(R=膨胀半径 m, 建议 1.5~2.5): '
                         '大厂房里 2D 图常把没扫到的地方也标成可走, 加这个当保险丝')
    ap.add_argument('--map2d-y', choices=('auto', 'standard', 'flipped'), default='auto',
                    help='2D 图的 y 方向: standard=ROS 标准(第0行=最大y), flipped=第0行=最小y, '
                         'auto=拿点云切片自动判(有 PCD 时推荐)')
    ap.add_argument('--from-2d-map', help='只有 2D 占据图时: 直接生成 2.5D 体素图(地板+竖墙)')
    ap.add_argument('--wall-height', type=float, default=2.0)
    ap.add_argument('--level-map', action='store_true',
                    help='拟合地面平面并整图找平(旋转到地面水平), 变换存在地图元数据里')
    ap.add_argument('--preserve-world-up',action='store_true',
                    help='保持重力竖直轴，仅平移地面参考；不旋平真实坡道')
    ap.add_argument('--auto-ground-range',action='store_true',
                    help='按 PCD 高度范围提取支撑面，保留连续楼梯的累计高度')
    ap.add_argument('--input-transform', help='原始 PCD 到找平图的已验证刚性变换 YAML; 不要输入已找平的 PCD')
    ap.add_argument('--local-ground', action='store_true', help='按局部水平面观测生成地面支撑, 仅补小闭合孔洞')
    ap.add_argument('--ground-cell', type=float, default=0.9)
    ap.add_argument('--ground-min-points', type=int, default=8)
    ap.add_argument('--ground-max-edge', type=float, default=0.35)
    ap.add_argument('--ground-search', nargs=2, type=float, default=[-1.0,1.2], metavar=('MIN','MAX'))
    ap.add_argument('--ground-tolerance', type=float, default=0.10)
    ap.add_argument('--ground-max-gap', type=float, default=0.15)
    ap.add_argument('--ground-max-height-delta', type=float, default=0.10)
    ap.add_argument('--terrain-2d', help='同时导出相对局部地面的 2D 栅格, 前缀不带扩展名; 图在找平坐标系')
    ap.add_argument('--flip-z', action='store_true',
                    help='地图 z 轴朝下时用: z -> floor_z - z(翻成"z 朝上、地面 z=0"), '
                         '需要配 --floor-z(原图里地面的 z, 例如 map1.pcd 约 1.0)')
    ap.add_argument('--floor-cell', type=float, default=2.0, help='分区地面高度统计的格子边长 m')
    ap.add_argument('--to-octomap', metavar='OUT.bt',
                    help='顺便导出标准 OctoMap .bt(可给 RViz Octomap / octomap 工具用)')
    ap.add_argument('--octomap-free-height', type=float, default=0.0, metavar='H',
                    help='>0 时把"同源 2D 图可走区域 × 地面上 H 米"写成**已知自由**叶, '
                         '导出的 .bt 就是占据/自由/未知三态的立体占用体积(不给则只有占据/未知)')
    ap.add_argument('--from-octomap', metavar='IN.bt',
                    help='不读 PCD: 直接读标准 OctoMap .bt 转成本包体素图')
    a = ap.parse_args()
    if a.local_ground and a.floor_from_map:
        ap.error('--local-ground 与 --floor-from-map 不能同时使用')
    if a.preserve_world_up and (a.level_map or a.input_transform or a.flip_z):
        ap.error('--preserve-world-up 不能与其他找平/翻转选项同时使用')
    if a.terrain_2d and not a.local_ground:
        ap.error('--terrain-2d 需要 --local-ground')
    res = 0.1 if a.res is None else a.res
    if a.from_octomap:
        vm = VoxelMap.from_octomap(a.from_octomap, res=a.res)
        print('来自 OctoMap:', vm.meta)
        y = vm.save(a.out)
        if a.to_octomap:
            print('再导出 .bt:', vm.to_octomap(a.to_octomap))
        print(vm)
        print('写出:', y)
        return
    if a.from_2d_map:
        flip2d = (a.map2d_y == 'flipped')
        if a.map2d_y == 'auto':
            print('注意: --from-2d-map 没有点云可对, y 方向按标准 ROS 读; '
                  '若有同源 PCD, 用 --map2d-y flipped 或干脆用 --floor-from-map 走点云+2D 混合')
        vm = voxelmap_from_2d(a.from_2d_map, res=res, floor_z=a.floor_z or 0.0,
                              wall_height=a.wall_height, floor_thickness=a.floor_thickness,
                              z_margin=a.z_margin, frame_id=a.frame_id, flip_y=flip2d)
        print('来自 2D 图:', vm.meta)
        print('写出:', vm.save(a.out), '(元数据', vm.stats(), ')')
        return
    if not a.pcd:
        raise SystemExit('要么给 pcd 路径, 要么用 --from-2d-map')
    pts = read_pcd(a.pcd)
    pts_raw = pts.copy()                      # 2D 图的 y 方向要在**原图系**里对, 别用变换后的
    print(f'读入 {len(pts)} 点: xyz 范围 {pts.min(0).round(2)} .. {pts.max(0).round(2)}')
    level = np.eye(4)          # 原图 -> 最终(规划)系 的总变换
    info, M = None, None
    if a.input_transform:
        from g1_nav3d.terrain import validate_level_transform
        tcfg = yaml.safe_load(open(a.input_transform))
        matrix = tcfg.get('T_original_to_leveled',tcfg.get('level_transform'))
        if matrix is None:
            raise SystemExit('变换 YAML 缺 T_original_to_leveled/level_transform')
        if tcfg.get('source') and os.path.realpath(a.pcd) != os.path.realpath(tcfg['source']):
            raise SystemExit('输入 PCD 与变换记录的原始 source 不符, 拒绝重复找平')
        level = validate_level_transform(matrix)
        pts = pts@level[:3,:3].T+level[:3,3]
    if a.flip_z:
        if a.floor_z is None:
            raise SystemExit('--flip-z 必须配 --floor-z(原图坐标系里地面的 z, 本包会用 z->floor_z-z)')
        F = np.eye(4)
        F[2, 2] = -1.0
        F[2, 3] = float(a.floor_z)
        pts = pts @ F[:3, :3].T + F[:3, 3]
        level = F@level
        print(f'翻转 z 轴: z -> {a.floor_z} - z(地面落到 z=0, "上"变成 +z)')
    if a.preserve_world_up:
        from g1_nav3d.terrain import preserve_up_transform
        M,info = preserve_up_transform(pts)
        pts = pts@M[:3,:3].T+M[:3,3]
        level = M@level
        print(f'保留世界竖直轴：地面参考 {info["floor_z_orig"]:.3f} m，仅做竖直平移')
    if a.level_map:
        M, info = level_transform(pts, cell=a.floor_cell * 2.5)   # 在翻转后的点云上找平(=修漂移)
        pts = pts @ M[:3, :3].T + M[:3, 3]
        level = M @ level
        print(f'找平: 原图地面倾斜 {info["tilt_deg"]:.2f}° (roll {info["roll_deg"]:+.2f}°, '
              f'pitch {info["pitch_deg"]:+.2f}°), 地面格 {info["floor_cells"]} 个, '
              f'内点 {info["inlier_cells"]} 个, 残差 RMS {info["floor_rms"]:.2f} m')
        x0, y0, cell, g = floor_height_grid(pts, cell=a.floor_cell)
        v = g[np.isfinite(g)]
        if len(v):
            print(f'找平后分区地面高度(z): 中位 {np.median(v):+.2f} m, '
                  f'10% {np.percentile(v, 10):+.2f}, 90% {np.percentile(v, 90):+.2f}, '
                  f'{len(v)} 格 -> 分布大说明还有多层/坡地, 不是没找平')
    vm = VoxelMap.from_points(pts, res=res, frame_id=a.frame_id, pad_xy=a.pad_xy,
                              z_min=a.z_min, z_max=a.z_max, z_margin=a.z_margin)
    if not np.allclose(level, np.eye(4)):
        vm.meta['level_transform'] = [[float(v) for v in row] for row in level]
        vm.meta['flip_z'] = bool(a.flip_z)
    if a.level_map or a.preserve_world_up:
        vm.meta['level_info'] = {k: (round(v, 4) if isinstance(v, float) else v)
                                 for k, v in info.items()}
        vm.meta['leveling_method'] = 'preserve_world_up' if a.preserve_world_up else 'fitted_plane'
    vm.meta['source_pcd'] = os.path.realpath(a.pcd)
    # This is the same original-frame profile used by the global ICP input.
    import json
    from pathlib import Path
    from fast_lio_localization.map_height import sha256
    sidecar=Path(a.pcd+'.height_filter.json')
    if sidecar.is_file():
        height=json.loads(sidecar.read_text())
        if height['pcd_sha256']!=sha256(a.pcd):
            raise SystemExit('地图高度过滤记录与PCD不符，请先重新执行 prepare_navigation_map.sh')
        vm.meta['ceiling_filter']={k:v for k,v in height.items() if k!='ground_models'}
    if a.input_transform:
        vm.meta['source_transform'] = os.path.realpath(a.input_transform)
    if a.local_ground:
        from g1_nav3d.terrain import local_ground,add_ground_support
        height,ground_info = local_ground(pts,vm,model_cell=a.ground_cell,
            min_points=a.ground_min_points,max_edge=a.ground_max_edge,
            z_search=None if a.auto_ground_range else a.ground_search,tolerance=a.ground_tolerance,
            max_gap=a.ground_max_gap,max_height_delta=a.ground_max_height_delta)
        if not ground_info.get('observed_columns'):
            raise SystemExit('没有可靠的局部地面观测: 检查 --ground-search 和地图高度')
        ground_info['added_support_voxels'] = add_ground_support(vm,height,a.floor_thickness)
        vm.meta['local_ground'] = ground_info
        print('局部地面:',ground_info)
    if a.floor_from_map:
        from g1_nav3d.voxelmap import detect_map2d_y_flip
        if a.map2d_y == 'auto':
            flip, score = detect_map2d_y_flip(a.floor_from_map, pts_raw)
            print(f'2D 图 y 方向自动判定: flip_y={flip} '
                  f'(标准读法对上点云 {score["standard"]:.0%}, 翻转读法 {score["flipped"]:.0%})')
        else:
            flip = (a.map2d_y == 'flipped')
            print(f'2D 图 y 方向: {"翻转(行0=最小y)" if flip else "标准 ROS"}')
        keep = None
        if a.floor_only_observed is not None:
            from g1_nav3d.voxelmap import observed_xy_mask
            keep = observed_xy_mask(vm, pts, a.floor_only_observed)
            print(f'地板只铺在"点云看过"的区域(膨胀 {a.floor_only_observed} m): '
                  f'覆盖 {int(keep.sum())} 列 / 全图 {keep.size} 列')
        if a.level_map:
            # 找平时拟合的平面是在"翻转之后"的点云上做的 -> 再套剩下的那一步就到最终系
            n = paint_floor_from_map(vm, a.floor_from_map, None, a.floor_thickness,
                                     plane=info['plane'], level=M, keep_xy=keep, flip_y=flip)
        else:
            if a.floor_z is None:
                raise SystemExit('--floor-from-map 要配 --floor-z(原图里地面的 z; 找平后可省略)')
            # 地面点按原图系算(常数 floor_z 或 z=0), 再整体套总变换
            n = paint_floor_from_map(vm, a.floor_from_map, a.floor_z, a.floor_thickness,
                                     plane=None, level=level, keep_xy=keep, flip_y=flip)
        print(f'用 {a.floor_from_map} 铺了 {n} 个地板格(找平后地平面 z=0)')
    y = vm.save(a.out)
    if a.terrain_2d:
        from g1_nav3d.terrain import project_terrain
        from pathlib import Path
        import json
        grid,stats = project_terrain(vm)
        prefix = os.path.expanduser(a.terrain_2d)
        os.makedirs(os.path.dirname(os.path.abspath(prefix)),exist_ok=True)
        Path(prefix+'.pgm').write_bytes(
            f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode()+grid[::-1].tobytes())
        with open(prefix+'.yaml','w') as f:
            yaml.safe_dump(dict(image=os.path.basename(prefix)+'.pgm',mode='trinary',
                resolution=vm.res,origin=[float(vm.origin[0]),float(vm.origin[1]),0.],
                negate=0,occupied_thresh=0.65,free_thresh=0.196),f,sort_keys=False)
        with open(prefix+'.json','w') as f:
            json.dump(dict(frame_id=vm.frame_id+'_level' if 'level_transform' in vm.meta else vm.frame_id,
                level_transform=vm.meta.get('level_transform'),local_ground=ground_info,
                stats=stats),f,indent=2)
        print('局部高度 2D 栅格:',prefix+'.yaml',stats)
    if a.to_octomap:
        free = None
        if a.octomap_free_height > 0:
            if not a.floor_from_map:
                raise SystemExit('--octomap-free-height 需要 --floor-from-map(自由空间按 2D 图的可走区域算)')
            from g1_nav3d.voxelmap import free_mask_from_map
            fz = 0.0 if not a.level_map else 0.0     # 地板已被找平/翻转到 z=0
            free, nfree = free_mask_from_map(vm, a.floor_from_map, floor_z=fz,
                                             height=a.octomap_free_height,
                                             plane=info['plane'] if a.level_map else None,
                                             level=M if a.level_map else level, flip_y=flip)
            print(f'已知自由空间: {nfree} 个写入(唯一格 {int(free.sum())})')
        print('导出 OctoMap .bt:', vm.to_octomap(a.to_octomap, free=free))
    print(vm)
    print('写出:', y, '(元数据', vm.stats(), ')')


if __name__ == '__main__':
    main()
