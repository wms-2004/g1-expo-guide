#!/usr/bin/env python3
"""全程 200 m 赛道路径规划 + 窄桥两种强制方案对比。

三种跑法:
  baseline  不加任何任务约束(基准)
  waypoint  在独木桥/S 弯桥上加"必经点", 分段规划后拼接
  blocked   把窄桥两侧的平地设为禁行(代价拉满), 一次性全程规划

用法: /usr/bin/python3 tools/plan_full_course.py --out ~/桌面/导航/g1_nav3d_demo/course/full
"""
import argparse
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.params import load_config                        # noqa: E402
from g1_nav3d.planner3d import path_clearance, plan_path       # noqa: E402
from g1_nav3d.voxelmap import VoxelMap                         # noqa: E402

MAP = os.path.expanduser('~/maps/course_200m.yaml')
START, GOAL = (2.0, 0.0, 0.1), (198.0, 0.0, 0.1)
BEAM_X = (92.5, 95.5)          # 独木桥:x 范围, 桥面 y=0±0.25, 面高 0.1
SBR_X = (167.5, 176.5)         # S 弯桥:x 范围, 中线 y=0.85*sin(2π(x-167.5)/4.5)
POLES_C = 42.0                 # 绕桩:5 根, x = c + (i-2)*1.1, y 交替 ±0.5


def beam_centerline(step=0.3, z=0.15):
    xs = np.arange(BEAM_X[0] + 0.25, BEAM_X[1], step)
    return [(float(x), 0.0, z) for x in xs]


def sbridge_centerline(step=0.4, z=0.15):
    xs = np.arange(SBR_X[0] + 0.4, SBR_X[1], step)
    ys = 0.85 * np.sin(2 * np.pi * (xs - SBR_X[0]) / 4.5)
    return [(float(x), float(y), z) for x, y in zip(xs, ys)]


def slalom_centerline(z=0.05):
    """绕桩的 S 形必经点: 每根桩的 x 处, 走到桩的**另一侧**(规则要求交替绕行)。"""
    out = []
    for i in range(5):
        px = POLES_C + (i - 2) * 1.1
        py = 0.5 if i % 2 == 0 else -0.5
        out.append((float(px), float(-py * 0.8), z))     # 从桩的另一侧过
    return out


def side_block_mask(v):
    """把独木桥/S 弯桥两侧的平地禁掉(保留桥面), 逼着走桥。"""
    occ = v.grid > 0
    nx, ny, nz = occ.shape
    x = v.origin[0] + (np.arange(nx) + 0.5) * v.res
    y = v.origin[1] + (np.arange(ny) + 0.5) * v.res
    X, Y = np.meshgrid(x, y, indexing='ij')
    block = np.zeros((nx, ny), bool)
    m = (X >= BEAM_X[0] - 0.6) & (X <= BEAM_X[1] + 0.6) & (np.abs(Y) > 0.26)
    block |= m
    m2 = (X >= SBR_X[0] - 0.4) & (X <= SBR_X[1] + 0.4)
    yc = 0.85 * np.sin(2 * np.pi * (X - SBR_X[0]) / 4.5)
    block |= m2 & (np.abs(Y - yc) > 0.27)
    # 只禁"地面上方 0~1.2 m"这一段, 不影响桥面本身
    out = np.zeros_like(occ)
    k0 = max(0, int((0.0 - v.origin[2]) / v.res))
    k1 = min(nz, int((1.2 - v.origin[2]) / v.res))
    out[:, :, k0:k1] = block[:, :, None]
    return out


def plan_chain(v, points, robot, cost, extra=None):
    full, seg = None, []
    for a, b in zip(points[:-1], points[1:]):
        p, info = plan_path(v, np.array(a, float), np.array(b, float), robot, cost,
                            extra_preblocked=extra)
        if p is None:
            return None, f'{a} -> {b} 无解'
        seg.append(info)
        full = p if full is None else np.vstack([full, p[1:]])
    return full, seg


def stats(path, v, robot, label):
    # 顶点太稀会漏判, 按 0.1 m 重采样后再统计"到底走没走桥面"
    dense = [path[0]]
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(np.linalg.norm(b - a) / 0.1))
        for t in np.linspace(0, 1, n + 1)[1:]:
            dense.append(a + t * (b - a))
    path = np.vstack(dense)
    d = np.linalg.norm(np.diff(path, axis=0), axis=1)
    length = float(d.sum())
    on_beam = ((path[:, 0] >= BEAM_X[0]) & (path[:, 0] <= BEAM_X[1]) &
               (np.abs(path[:, 1]) <= 0.25) & (path[:, 2] > 0.13)).sum()
    xs = np.arange(SBR_X[0] + 0.4, SBR_X[1], 0.2)
    yc = 0.85 * np.sin(2 * np.pi * (xs - SBR_X[0]) / 4.5)
    on_sb = 0
    for x, y in zip(xs, yc):
        near = np.abs(path[:, 0] - x) < 0.15
        if near.any() and (np.abs(path[near, 1] - y) < 0.3).all() and path[near, 2].mean() > 0.13:
            on_sb += 1
    row = dict(mode=label, length=round(length, 2), z_min=round(float(path[:, 2].min()), 2),
               z_max=round(float(path[:, 2].max()), 2), points=int(len(path)),
               on_beam_points=int(on_beam), on_sbridge_sections=int(on_sb),
               clearance=round(float(path_clearance(path, v, robot)), 2))
    return row


def render(v, paths, out):
    from PIL import Image, ImageDraw, ImageFont
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.sans-serif'] = ['Noto Sans CJK JP', 'Noto Sans CJK SC']
    plt.rcParams['axes.unicode_minus'] = False
    occ = v.grid > 0
    nz = occ.shape[2]
    top = nz - 1 - np.argmax(occ[:, :, ::-1], axis=2)
    z = v.origin[2] + (top + 1) * v.res
    # 整条赛道俯视 + 三条路径
    nx, ny = z.shape
    img = Image.new('RGB', (2000, 300), (255, 255, 255))
    d = ImageDraw.Draw(img)
    f = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc', 18)
    for i in range(nx):
        t = (i / nx) * 2000
        d.line([t, 300 - 200 * min(1.0, z[i].max() / 1.0), t, 300], fill=(235, 235, 220))
    colors = {'baseline': (150, 150, 150), 'waypoint': (0, 90, 255), 'blocked': (220, 30, 30)}
    for name, p in paths.items():
        pts = [(float(q[0]) / 200 * 2000, 300 - 260 * float(q[2])) for q in p]
        d.line(pts, fill=colors[name], width=3)
    d.text((8, 6), '全程 200 m 路径(高度轴放大): 灰=基线, 蓝=必经点, 红=两侧禁行', font=f, fill=(0, 0, 0))
    for cx, nm in ((16, '台阶'), (42, '绕桩'), (68, '斜坡'), (94, '独木桥'),
                   (120, '螺旋'), (146, '对称坡'), (172, 'S弯桥')):
        px = cx / 200 * 2000
        d.line([px, 20, px, 300], fill=(200, 200, 200))
        d.text((px + 3, 22), nm, font=f, fill=(60, 60, 60))
    img.save(out + '_top.png')
    # 独木桥/S 弯桥局部
    fig, axes = plt.subplots(1, 2, figsize=(16, 5))
    for ax, (x0, x1, nm) in zip(axes, ((BEAM_X[0] - 1.5, BEAM_X[1] + 1.5, '独木桥'),
                                       (SBR_X[0] - 1.0, SBR_X[1] + 1.0, 'S 弯桥'))):
        i0, i1 = int(x0 / v.res), int(x1 / v.res)
        Xs, Ys = np.meshgrid(v.origin[0] + (np.arange(i0, i1) + 0.5) * v.res,
                             v.origin[1] + (np.arange(ny) + 0.5) * v.res, indexing='ij')
        ax.pcolormesh(Xs, Ys, np.maximum(z[i0:i1, :], 0), cmap='terrain', shading='auto')
        for name, p in paths.items():
            sel = (p[:, 0] >= x0) & (p[:, 0] <= x1)
            if sel.any():
                ax.plot(p[sel, 0], p[sel, 1], color=np.array(colors[name]) / 255, lw=2, label=name)
        ax.set_title(nm)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out + '_zoom.png', dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=MAP)
    ap.add_argument('--out', default=os.path.expanduser('~/桌面/导航/g1_nav3d_demo/course/full'))
    a = ap.parse_args()
    cfg = load_config()
    robot, cost = cfg['robot_model'], cfg['cost_model']
    v = VoxelMap.load(a.map)
    body = [slalom_centerline(), beam_centerline(), sbridge_centerline()]
    rows, paths = [], {}

    t0 = time.time()
    p, info = plan_path(v, np.array(START), np.array(GOAL), robot, cost)
    rows.append(stats(p, v, robot, 'baseline'))
    rows[-1]['time'] = round(time.time() - t0, 1)
    paths['baseline'] = p
    print('baseline   全程', rows[-1])

    t0 = time.time()
    chain = [START] + body[0] + body[1] + [GOAL]
    p, info = plan_chain(v, chain, robot, cost)
    rows.append(stats(p, v, robot, 'waypoint'))
    rows[-1]['time'] = round(time.time() - t0, 1)
    paths['waypoint'] = p
    print('waypoint   全程', rows[-1])

    t0 = time.time()
    p, info = plan_path(v, np.array(START), np.array(GOAL), robot, cost,
                        extra_preblocked=side_block_mask(v))
    rows.append(stats(p, v, robot, 'blocked'))
    rows[-1]['time'] = round(time.time() - t0, 1)
    paths['blocked'] = p
    print('blocked    全程', rows[-1])

    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    render(v, paths, a.out)
    json.dump(rows, open(a.out + '.json', 'w'), ensure_ascii=False, indent=2)
    print('\n| 方案 | 全长 m | z 范围 | 走桥面点数 | S 桥段数 | 离障 | 耗时 s |')
    print('|---|---|---|---|---|---|---|')
    for r in rows:
        print(f"| {r['mode']} | {r['length']} | {r['z_min']}~{r['z_max']} | {r['on_beam_points']} "
              f"| {r['on_sbridge_sections']} | {r['clearance']} | {r['time']} |")
    print('出图:', a.out + '_top.png', a.out + '_zoom.png')


if __name__ == '__main__':
    main()
