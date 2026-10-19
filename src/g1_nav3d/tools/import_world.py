#!/usr/bin/env python3
"""Gazebo .world / .sdf (以及 URDF 的 <collision>) -> 3D 体素图。

不依赖 Gazebo / SDFormat 库, 只用 XML + NumPy 把盒/圆柱/球/平面栅格化成体素,
这样同一份场景描述既能给 Gazebo 用, 也能直接拿来离线验证 g1_nav3d 的路径规划。

用法:
  /usr/bin/python3 tools/import_world.py 场景.world --out ~/maps/scene --res 0.1
  /usr/bin/python3 tools/import_world.py 场景.world --out ~/maps/scene --list   # 只打印解析出的几何

支持的 SDF 子集:
  <model>/<link>/<collision|visual>/<geometry> 下: <box><size>, <cylinder><radius><length>,
  <sphere><radius>, <plane>; 位姿用 <pose>x y z roll pitch yaw</pose> (或 7 维四元数),
  也认 URDF 的 <origin xyz=".." rpy=".."/>。嵌套 <model> 的位姿会逐级叠加。
  <mesh>/<heightmap>/<include> 会打印警告并跳过(需要时用 PCD 或先导出 STL)。
  <plane> 是无限平面, 只有配 --floor-thickness 时才会铺成一层地板(默认跳过)。
"""
import argparse
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.voxelmap import VoxelMap                        # noqa: E402


def _rpy_to_mat(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def _quat_to_mat(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])


def _pose_mat(text):
    v = [float(t) for t in text.replace(',', ' ').split()]
    T = np.eye(4)
    if len(v) >= 6:
        T[:3, :3] = _rpy_to_mat(v[3], v[4], v[5])
        T[:3, 3] = v[:3]
    elif len(v) == 7:
        T[:3, :3] = _quat_to_mat(*v[3:])
        T[:3, 3] = v[:3]
    elif len(v) == 3:
        T[:3, 3] = v
    else:
        raise ValueError(f'看不懂的位姿: {text!r}')
    return T


def _local_transform(el):
    """元素自身的位姿: <pose> 或 URDF 的 <origin xyz rpy>。"""
    for tag, attr in (('pose', None), ('origin', ('xyz', 'rpy'))):
        child = el.find(tag)
        if child is None or not (child.text or '').strip() and attr is None:
            continue
        if attr is None:
            return _pose_mat(child.text)
        xyz = [float(v) for v in (child.get('xyz') or '0 0 0').split()]
        rpy = [float(v) for v in (child.get('rpy') or '0 0 0').split()]
        T = np.eye(4)
        T[:3, :3] = _rpy_to_mat(*rpy)
        T[:3, 3] = xyz
        return T
    return np.eye(4)


def parse_geometry(path):
    """-> [(kind, params, 4x4 world transform, name)], kind ∈ box/cylinder/sphere/plane"""
    root = ET.parse(os.path.expanduser(path)).getroot()
    out, skipped = [], []

    def walk(el, T, name):
        T = T @ _local_transform(el)
        geo = el.find('geometry')
        if geo is not None:
            for kind, params in _read_geometry(geo):
                if kind is None:
                    skipped.append((name, params))
                else:
                    out.append((kind, params, T, name))
        for child in el:
            if child.tag in ('pose', 'origin', 'geometry', 'size', 'radius', 'length',
                             'uri', 'name', 'normal', 'visual', 'collision'):
                continue
            child_name = child.get('name') or name
            walk(child, T, child_name)
        # <visual>/<collision> 本身也带位姿, 单独走一遍(它们不是上面那批"叶子"标签)
        for tag in ('visual', 'collision'):
            for child in el.findall(tag):
                walk(child, T, f'{name}/{child.get("name") or tag}')

    walk(root, np.eye(4), root.get('name') or root.tag)
    return out, skipped


def _read_geometry(geo):
    res = []
    for child in geo:
        if child.tag == 'box':
            size = [float(v) for v in child.findtext('size', '').split()]
            res.append(('box', {'size': np.array(size)}))
        elif child.tag == 'cylinder':
            res.append(('cylinder', {'radius': float(child.findtext('radius')),
                                     'length': float(child.findtext('length'))}))
        elif child.tag == 'sphere':
            res.append(('sphere', {'radius': float(child.findtext('radius'))}))
        elif child.tag == 'plane':
            res.append(('plane', {}))
        else:
            res.append((None, child.tag))
    return res or [(None, 'geometry 为空')]


def _aabb(kind, p, T):
    if kind == 'box':
        h = p['size'] / 2.0
        corners = np.array([[sx * h[0], sy * h[1], sz * h[2]]
                            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    elif kind == 'cylinder':
        r, half = p['radius'], p['length'] / 2.0
        ang = np.linspace(0, 2 * np.pi, 16, endpoint=False)
        ring = np.stack([r * np.cos(ang), r * np.sin(ang), np.zeros_like(ang)], 1)
        corners = np.vstack([ring + [0, 0, half], ring - [0, 0, half]])
    elif kind == 'sphere':
        r = p['radius']
        corners = np.array([[sx * r, sy * r, sz * r]
                            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    else:
        return None
    world = corners @ T[:3, :3].T + T[:3, 3]
    return world.min(0), world.max(0)


def rasterize(prims, res=0.1, pad=0.5, floor_thickness=0.0, max_cells=60000000):
    """把几何体填成 (grid, origin, res, 统计)。"""
    boxes = [_aabb(k, p, T) for k, p, T, _ in prims if k != 'plane']
    boxes = [b for b in boxes if b is not None]
    if not boxes:
        raise ValueError('场景里没有可栅格化的几何体(box/cylinder/sphere)')
    lo = np.min([b[0] for b in boxes], axis=0) - pad
    hi = np.max([b[1] for b in boxes], axis=0) + pad
    if floor_thickness > 0:                       # 无限平面 -> 一层地板
        lo = np.minimum(lo, [lo[0], lo[1], -floor_thickness])
        hi = np.maximum(hi, [hi[0], hi[1], 0.0])
    origin = np.floor(lo / res) * res
    shape = np.ceil((hi - origin) / res).astype(int) + 1
    if int(np.prod(shape)) > max_cells:
        raise ValueError(f'场景栅格 {shape.tolist()} 太大({int(np.prod(shape)) / 1e6:.0f}M 格), '
                         f'把 --res 调大或裁掉远处的墙体')
    grid = np.zeros(shape, np.uint8)
    # 每个几何体只在自己 AABB 的格子里做局部坐标判定(不是全图)
    xyz = [origin[0] + (np.arange(shape[0]) + 0.5) * res,
           origin[1] + (np.arange(shape[1]) + 0.5) * res,
           origin[2] + (np.arange(shape[2]) + 0.5) * res]
    for kind, p, T, name in prims:
        if kind == 'plane':
            if floor_thickness > 0:
                # 无限平面: 以平面自身高度为地板**上表面**, 向下铺 floor_thickness
                z0 = float(T[:3, 3][2])
                k_top = int(np.floor((z0 - origin[2]) / res + 1e-6))       # 开区间上界
                k_bot = int(np.floor((z0 - floor_thickness - origin[2]) / res + 1e-6))
                grid[:, :, max(0, k_bot):max(1, k_top)] = 1
            continue
        blo, bhi = _aabb(kind, p, T)
        i0 = np.clip(np.floor((blo - origin) / res).astype(int), 0, shape)
        i1 = np.clip(np.ceil((bhi - origin) / res).astype(int) + 1, 0, shape)
        if np.any(i1 <= i0):
            continue
        X, Y, Z = np.meshgrid(xyz[0][i0[0]:i1[0]], xyz[1][i0[1]:i1[1]],
                              xyz[2][i0[2]:i1[2]], indexing='ij')
        pts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
        local = (pts - T[:3, 3]) @ T[:3, :3]          # 旋转矩阵正交 -> 逆 = 转置
        if kind == 'box':
            h = p['size'] / 2.0 + res * 0.5           # 半个体素容差, 薄墙不会被漏掉
            m = np.all(np.abs(local) <= h, axis=1)
        elif kind == 'cylinder':
            # 细柱子(比赛桩 0.03 m)在 0.1 m 体素下会整个落在格子之间 -> 用 0.7 格容差保住
            m = (np.abs(local[:, 2]) <= p['length'] / 2.0 + res * 0.5) & \
                (np.hypot(local[:, 0], local[:, 1]) <= p['radius'] + res * 0.7)
        else:
            m = np.linalg.norm(local, axis=1) <= p['radius'] + res * 0.7
        if not m.any():
            # 兜底: 任何几何体都不能被静默丢掉 —— 至少要占住离它中心最近的那一格
            gi = np.clip(np.round((T[:3, 3] - origin) / res - 0.5).astype(int), 0, shape - 1)
            grid[gi[0], gi[1], gi[2]] = 1
            continue
        sub = grid[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]]
        # 注意: sub 不是 C 连续视图, sub.reshape(-1) 会**拷贝**, 写不回去; 用布尔掩码直接写
        sub[m.reshape(sub.shape)] = 1
    return grid, origin, res, dict(primitives=len(prims))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('world')
    ap.add_argument('--out', help='输出前缀(不带扩展名)')
    ap.add_argument('--res', type=float, default=0.1)
    ap.add_argument('--pad', type=float, default=0.5)
    ap.add_argument('--floor-thickness', type=float, default=0.0,
                    help='>0 时把 <plane>(无限地面)铺成这么厚的一层地板')
    ap.add_argument('--list', action='store_true', help='只打印解析到的几何, 不写文件')
    a = ap.parse_args()
    prims, skipped = parse_geometry(a.world)
    print(f'{a.world}: 解析到 {len(prims)} 个几何体')
    for k, p, T, name in prims:
        s = ' '.join(f'{kk}={np.round(vv, 3).tolist() if isinstance(vv, np.ndarray) else round(vv, 3)}'
                     for kk, vv in p.items())
        print(f'  {k:9s} {name:28s} pos={np.round(T[:3, 3], 3).tolist()} {s}')
    for name, tag in skipped:
        print(f'  [跳过] {name}: {tag}(不支持, 需要的话先转 PCD/STL)')
    if a.list:
        return
    if not a.out:
        raise SystemExit('要么给 --out, 要么用 --list')
    grid, origin, res, extra = rasterize(prims, res=a.res, pad=a.pad,
                                         floor_thickness=a.floor_thickness)
    vm = VoxelMap(grid, res, origin)
    vm.meta.update(source_world=os.path.basename(a.world), skipped=[t for _, t in skipped],
                   **extra)
    print(vm)
    print('写出:', vm.save(a.out))


if __name__ == '__main__':
    main()
