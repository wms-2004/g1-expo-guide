#!/usr/bin/env python3
"""离线预览: 载入 3D 体素图 -> 三层栅格 -> 3D 规划 -> 俯视图 / 3D 图 / 行走 GIF。

用法:
  /usr/bin/python3 tools/plan_preview.py --map ~/g1_nav_ws/maps/vln_demo.yaml --out /tmp/preview
  /usr/bin/python3 tools/plan_preview.py --map ... --start x y z --goal x y z
"""
import argparse
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                                    # noqa: E402
from scipy import ndimage                                          # noqa: E402

from g1_nav3d.params import load_config                            # noqa: E402
from g1_nav3d.planner3d import (build_layers, path_clearance,       # noqa: E402
                                plan_path)
from g1_nav3d.voxelmap import VoxelMap                             # noqa: E402

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


def auto_endpoints(lay, vmap):
    """最大连通可行区里挑一对最远的点(先远离质心, 再取最远)。"""
    lab, n = ndimage.label(lay.traversable)
    sizes = np.bincount(lab.ravel())
    sizes[0] = 0
    big = int(sizes.argmax())
    idx = np.argwhere(lab == big)
    pts = vmap.idx_to_world(idx)
    c = pts.mean(0)
    a = pts[int(np.argmax(np.linalg.norm(pts - c, axis=1)))]
    b = pts[int(np.argmax(np.linalg.norm(pts - a, axis=1)))]
    return a, b, int(sizes[big]), int(n - 1)


def render_top(vmap, lay, path, px_per_m=10):
    """俯视图: x 向右, y 向上。底图=每列最高占据高度灰度, 绿=可通行, 橙=禁行, 蓝=路径。"""
    nx, ny, nz = vmap.shape
    zz = np.arange(nz)[None, None, :]
    top = np.where(lay.occupied, zz, -1).max(axis=2)                 # (nx, ny) 最高占据层
    gray = np.full((nx, ny), 255, np.uint8)
    m = top >= 0
    if m.any():
        lo, hi = top[m].min(), top[m].max()
        gray[m] = (245 - 190 * (top[m] - lo) / max(1e-6, hi - lo)).astype(np.uint8)
    rgb = np.stack([gray] * 3, -1).astype(np.float32)
    trav = lay.traversable.any(axis=2)
    pre = (lay.standable & ~lay.traversable).any(axis=2)   # 能站但被禁行(贴高墙/边沿)
    rgb[trav] = 0.35 * rgb[trav] + 0.65 * np.array([110, 225, 110])
    rgb[pre] = 0.55 * rgb[pre] + 0.45 * np.array([255, 170, 60])
    img = Image.fromarray(np.flipud(rgb.transpose(1, 0, 2).astype(np.uint8)))   # y 向上
    img = img.resize((nx * px_per_m, ny * px_per_m), Image.NEAREST)

    def to_px(p):
        return ((p[0] - vmap.origin[0]) / vmap.res * px_per_m,
                img.height - (p[1] - vmap.origin[1]) / vmap.res * px_per_m)

    d = ImageDraw.Draw(img, 'RGBA')
    f = ImageFont.truetype(FONT, 26)
    d.text((12, 10), f'3D 体素图 {vmap.shape} @ {vmap.res} m   绿=可通行 橙=禁行 深色=障碍',
           font=f, fill=(15, 15, 15, 255), stroke_width=3, stroke_fill=(255, 255, 255, 255))
    if path is not None:
        p = [to_px(q) for q in path]
        d.line(p, fill=(20, 90, 255, 255), width=4)
        for q, col, txt in ((p[0], (0, 165, 0), 'start'), (p[-1], (220, 0, 0), 'goal')):
            d.ellipse([q[0] - 8, q[1] - 8, q[0] + 8, q[1] + 8], fill=col + (255,))
            d.text((q[0] + 10, q[1] - 30), txt, font=f, fill=col + (255,),
                   stroke_width=3, stroke_fill=(255, 255, 255, 255))
    return img, to_px


def top_view(vmap, lay, path, out, px_per_m=10):
    img, _ = render_top(vmap, lay, path, px_per_m)
    img.save(out)
    return img


def view3d(vmap, lay, path, out, max_points=60000):
    idx = np.argwhere(lay.occupied)
    if len(idx) > max_points:
        idx = idx[np.random.default_rng(0).choice(len(idx), max_points, replace=False)]
    pts = vmap.idx_to_world(idx)
    fig = plt.figure(figsize=(11, 8))
    ax = fig.add_subplot(111, projection='3d')
    ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=1.0, c='0.45', alpha=0.5, label='occupied')
    trav = vmap.idx_to_world(np.argwhere(lay.traversable))
    if len(trav):
        trav = trav[::max(1, len(trav) // 20000)]
        ax.scatter(trav[:, 0], trav[:, 1], trav[:, 2], s=1.2, c='#7fe07f', alpha=0.6,
                   label='traversable')
    if path is not None:
        ax.plot(path[:, 0], path[:, 1], path[:, 2], color='#1e5aff', lw=3, label='3D path')
        ax.scatter(*path[0], c='g', s=60, label='start')
        ax.scatter(*path[-1], c='r', s=60, label='goal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_zlabel('z (m)')
    ax.set_box_aspect(vmap.shape)
    ax.legend(loc='upper right', fontsize=9)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)


def walk_gif(vmap, lay, path, out, frames=28, scale=9):
    from PIL import Image as I
    base, to_px = render_top(vmap, lay, path)
    base = base.convert('RGB')
    p = np.array([to_px(q) for q in path])
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
    shots = []
    for k in range(frames):
        t = s[-1] * k / (frames - 1)
        i = int(np.clip(np.searchsorted(s, t) - 1, 0, len(p) - 2))
        a = 0.0 if s[i] == s[i + 1] else (t - s[i]) / (s[i + 1] - s[i])
        q = p[i] + a * (p[i + 1] - p[i])
        yaw = np.arctan2(*(p[i + 1] - p[i])[::-1])
        fr = base.copy()
        d = ImageDraw.Draw(fr, 'RGBA')
        c, sn = np.cos(yaw), np.sin(yaw)
        rad = 0.35 / vmap.res
        poly = [(q[0] + c * dx - sn * dy, q[1] + sn * dx + c * dy)
                for dx, dy in ((-rad, -rad), (rad, -rad), (rad, rad), (-rad, rad))]
        d.polygon(poly, fill=(20, 90, 255, 220))
        shots.append(fr.convert('P', palette=I.ADAPTIVE, colors=128))
    shots[0].save(out, save_all=True, append_images=shots[1:], duration=140, loop=0, optimize=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', help='体素图 .yaml/.npz')
    ap.add_argument('--scene', help='或直接用合成场景: flat/step10/wall60/overhang10/gap70')
    ap.add_argument('--crop', nargs=6, type=float, metavar=('X0', 'X1', 'Y0', 'Y1', 'Z0', 'Z1'),
                    help='先裁剪地图再规划(大图必须裁, 否则建层会吃满内存)')
    ap.add_argument('--support', type=float, help='覆盖 support_xy_radius(点云稀疏时放宽)')
    ap.add_argument('--config', default=None)
    ap.add_argument('--start', nargs=3, type=float)
    ap.add_argument('--goal', nargs=3, type=float)
    ap.add_argument('--out', required=True, help='输出前缀')
    a = ap.parse_args()

    cfg = load_config(a.config)
    if a.scene:
        from g1_nav3d.scenes import (corridor_with_gap, corridor_with_obstacle,
                                     corridor_with_overhang, flat_room)
        vmap = {'flat': lambda: flat_room(),
                'step10': lambda: corridor_with_obstacle(0.10),
                'wall60': lambda: corridor_with_obstacle(0.60),
                'overhang10': lambda: corridor_with_overhang(1.00),
                'gap70': lambda: corridor_with_gap(0.70)}[a.scene]()
    else:
        vmap = VoxelMap.load(a.map)
    if a.crop:
        from g1_nav3d.planner3d import crop as crop_map
        x0, x1, y0, y1, z0, z1 = a.crop
        vmap = crop_map(vmap, (x0, y0, z0), (x1, y1, z1))
        print(f'裁剪后 {vmap.shape} ({vmap.stats()["extent"]} m)')
    robot, cost = cfg['robot_model'], cfg['cost_model']
    if a.support:
        robot.support_xy_radius = a.support
    print(f'地图 {vmap}  机器人: 步高 {robot.step_up} m, 机体 {robot.segments()}')
    lay = build_layers(vmap, robot, cost)
    print(f'可站立 {int(lay.standable.sum())} 体素, 禁行 {int(lay.preblocked.sum())}, '
          f'可通行 {int(lay.traversable.sum())}')
    if a.start and a.goal:
        start, goal = np.array(a.start), np.array(a.goal)
    else:
        start, goal, big, comps = auto_endpoints(lay, vmap)
        print(f'自动选点(最大连通块 {big} 体素 / 共 {comps} 块): '
              f'{start.round(2)} -> {goal.round(2)}')
    path, info = plan_path(vmap, start, goal, robot, cost, layers=lay,
                           max_nodes=cfg['planner']['max_nodes'])
    if path is None:
        print('没有找到路径:', info)
        top_view(vmap, lay, None, a.out + '_top.png')
        return
    clr = path_clearance(path, vmap)
    print(f'路径 {info["waypoints"]} 个点, 长 {info["length"]:.2f} m, 高度 '
          f'{path[:, 2].min():.2f}..{path[:, 2].max():.2f} m, 水平离障 {clr:.2f} m')
    top_view(vmap, lay, path, a.out + '_top.png')
    view3d(vmap, lay, path, a.out + '_3d.png')
    walk_gif(vmap, lay, path, a.out + '.gif')
    print('出图:', a.out + '_top.png', a.out + '_3d.png', a.out + '.gif')


if __name__ == '__main__':
    main()
