#!/usr/bin/env python3
"""窄道/间隙体检: 这份地图上机器人(默认 0.37 m 半径)还剩多少余量, 哪些地方最紧。

  /usr/bin/python3 tools/audit_clearance.py --map ~/maps/map1_nav_obs3.yaml \
      --start 30.5 51.5 --goal -28.5 -48.9 --out ~/桌面/导航/g1_nav3d_demo/audit

做三件事:
  1) 俯视余量场: 每个可通行格到最近障碍的水平距离(扣掉机器人半径 = 余量);
  2) 沿规划路径逐点算余量, 报出最紧的几处(坐标 + 米数), 上机时就盯这些地方;
  3) 出图: 地图 + 路径(按余量着色) + 最紧处打圈 + 余量直方图。
"""
import argparse
import os
import sys

import numpy as np
from scipy import ndimage

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.params import load_config                       # noqa: E402
from g1_nav3d.planner3d import build_layers, plan_path        # noqa: E402
from g1_nav3d.voxelmap import VoxelMap                        # noqa: E402


def robot_radius(robot):
    """机体最粗那段的半径 + 安全边 = 过道要留的半宽。"""
    segs = robot.segments()
    return max(r for _, _, r in segs) + robot.safety_margin


def margin_field(vmap, lay, robot, z_lo=0.1, z_hi=1.4, radius=None):
    """(余量场, 可通行 mask, 不可通行 mask)。

    **口径必须和规划器一致**: 用 `lay.traversable`(机体半径、步高、边缘安全带都算过了)
    当"能站的地方", 余量 = 到这个集合边界的水平距离 —— 余量 0.2 m 就是"再往外 0.2 m
    就会碰到东西/掉下沿"。

    早先想直接量"到最近障碍的距离 - 机体半径", 但这份点云的地面层本身比铺的地板高
    0~0.3 m(漂移), 按 0.1~1.4 m 统计会把地面也算成障碍, 报出一堆假窄点(实测踩过)。
    """
    trav = lay.traversable.any(axis=2)
    d = ndimage.distance_transform_edt(trav) * vmap.res
    return d, trav, ~trav


def path_margin(path, vmap, lay, robot):
    """沿路径逐点余量(按 0.1 m 采样)。"""
    mg, _, _ = margin_field(vmap, lay, robot)
    seg = np.diff(path, axis=0)
    L = np.linalg.norm(seg, axis=1).sum()
    n = max(2, int(L / 0.1))
    t = np.linspace(0, 1, n)
    ts = np.concatenate([[0], np.cumsum(np.linalg.norm(seg, axis=1))]) / max(1e-9, L)
    pts = np.stack([np.interp(t, ts, path[:, k]) for k in range(3)], 1)
    i = np.clip(vmap.world_to_idx(pts)[:, :2], 0, np.array(vmap.shape[:2]) - 1)
    return pts, mg[i[:, 0], i[:, 1]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--start', nargs=3, type=float)
    ap.add_argument('--goal', nargs=3, type=float)
    ap.add_argument('--radius', type=float, help='覆盖机器人半径(默认取配置里最粗那段+安全边)')
    ap.add_argument('--tight', type=float, default=0.15, help='余量低于这个值算"紧"(m)')
    ap.add_argument('--out', help='出图前缀(不给就不画图)')
    a = ap.parse_args()
    cfg = load_config()
    robot, cost = cfg['robot_model'], cfg['cost_model']
    rr = robot_radius(robot) if a.radius is None else a.radius
    vmap = VoxelMap.load(a.map)
    lay = build_layers(vmap, robot, cost)
    mg, trav, obst = margin_field(vmap, lay, robot)
    m = mg[trav]
    print(f'地图 {vmap}  机体最粗半径+安全边 {rr:.2f} m(已算进可通行集)')
    print(f'可通行面积 {trav.sum() * vmap.res**2:.0f} m²')
    print('余量(可通行区域内, 到"不能再走"的边界的水平距离; 余量 0 就是刚好贴着机体半径):')
    print('  中位 %+.2f m, 10%% %+.2f m, 最小 %+.2f m' % (
        np.median(m), np.percentile(m, 10), m.min()))
    print('  余量 <%.2f m 的面积: %.0f m² (占可通行 %.1f%%)' % (
        a.tight, (m < a.tight).sum() * vmap.res**2, 100 * (m < a.tight).mean()))
    # 找出最紧的几处(按 2 m 网格聚类)
    tight = np.argwhere(trav & (mg < a.tight))
    if len(tight):
        w = vmap.idx_to_world(np.stack([tight[:, 0], tight[:, 1], np.zeros(len(tight), int)], 1))
        cell = np.floor(w[:, :2] / 2.0).astype(int)
        uq, inv = np.unique(cell, axis=0, return_inverse=True)
        order = np.argsort(mg[tight[:, 0], tight[:, 1]])
        seen, spots = set(), []
        for k in order:
            c = tuple(cell[k])
            if c in seen:
                continue
            seen.add(c)
            spots.append((round(float(w[k, 0]), 1), round(float(w[k, 1]), 1),
                          round(float(mg[tight[k, 0], tight[k, 1]]), 2)))
            if len(spots) >= 10:
                break
        print(f'最紧的 {len(spots)} 处(x, y, 余量):')
        for s in spots:
            print(f'   {s[0]:7.1f}, {s[1]:7.1f}   余量 {s[2]:+.2f} m')
    else:
        print('没有低于阈值的窄点 ✓')
        spots = []
    p = None
    if a.start and a.goal:
        p, info = plan_path(vmap, np.array(a.start), np.array(a.goal), robot, cost, layers=lay)
        if p is None:
            print('起终点无解:', info)
        else:
            pts, pm = path_margin(p, vmap, lay, robot)
            k = int(np.argmin(pm))
            print(f'路径 {info["length"]:.1f} m / {info["waypoints"]} 点; '
                  f'全程最小余量 {pm.min():+.2f} m, 出现在 ({pts[k, 0]:.1f}, {pts[k, 1]:.1f})')
    if a.out:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        plt.rcParams['font.sans-serif'] = ['Noto Sans CJK JP', 'Noto Sans CJK SC']
        plt.rcParams['axes.unicode_minus'] = False
        fig, axes = plt.subplots(1, 2, figsize=(20, 9), dpi=100, facecolor='#0d1117')
        x0, x1 = vmap.origin[0], vmap.origin[0] + vmap.shape[0] * vmap.res
        y0, y1 = vmap.origin[1], vmap.origin[1] + vmap.shape[1] * vmap.res
        show = np.where(trav, mg, np.nan)
        im = axes[0].imshow(show.T, origin='lower', extent=(x0, x1, y0, y1), cmap='RdYlGn',
                            vmin=-0.2, vmax=1.2, interpolation='nearest')
        axes[0].imshow(np.where(obst, 0, np.nan).T, origin='lower', extent=(x0, x1, y0, y1),
                       cmap='gray', vmin=0, vmax=1)
        if p is not None:
            axes[0].plot(p[:, 0], p[:, 1], color='#1f6feb', lw=1.6)
        for sx, sy, sv in spots:
            axes[0].plot(sx, sy, 'o', mfc='none', mec='#ffffff', ms=12)
        axes[0].set_aspect('equal')
        axes[0].set_title('余量场(绿=宽, 红=紧; 白圈=最紧的几处; 深色=障碍)',
                          color='#e6edf3', fontsize=13)
        plt.colorbar(im, ax=axes[0], shrink=0.8).set_label('余量 (m)', color='#8b949e')
        axes[1].hist(np.clip(m, -0.4, 1.5), bins=60, color='#3fb950')
        axes[1].axvline(a.tight, color='#f85149', ls='--')
        axes[1].set_yscale('log')
        axes[1].set_title(f'可通行区的余量分布(虚线={a.tight} m)\n'
                          f'<{a.tight} m 的占 {100*(m<a.tight).mean():.1f}%', color='#e6edf3', fontsize=13)
        axes[1].set_xlabel('余量 (m)'); axes[1].set_ylabel('格数(对数)')
        for ax in axes:
            ax.tick_params(colors='#8b949e')
            ax.xaxis.label.set_color('#8b949e'); ax.yaxis.label.set_color('#8b949e')
        fig.tight_layout()
        fig.savefig(a.out + '_clearance.png', facecolor=fig.get_facecolor())
        print('出图', a.out + '_clearance.png')


if __name__ == '__main__':
    main()
