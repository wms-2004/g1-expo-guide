#!/usr/bin/env python3
"""人形机器人 200 m 障碍赛道(参照世界人形机器人运动会 100 m 越障赛规格)。

沿 +x 方向 200 m 直线, 障碍按间距均匀排布(中线 y=0):
  16  直线台阶   4.0×2.4 m, 5 级上 + 1 m 平台 + 5 级下, 步高 0.15 / 踏深 0.30
  42  绕桩       5 根桩, 间距 1.1 m, 交替左右(S 形); 桩径 0.05 m(体素下限, 规格 0.03)
  68  连续斜坡   7.4×2.4 m, 15° 上+下
  94  独木桥     3.0×0.5 m, 桥面高出平地 0.1 m(不挖沟)
 120  螺旋台阶   5.04×3.0 m, 半圆 6 上 + 平台 + 6 下, 步高 0.15
 146  对称斜坡   3.0×3.0 m, 20° 左右对称(屋脊)
 172  S 弯桥     0.5 m 宽曲线窄桥, 桥面高 0.1 m(不挖沟)

用法:
  /usr/bin/python3 tools/make_course.py --out ~/maps/course_200m --img ~/桌面/导航/g1_nav3d_demo/course
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.voxelmap import VoxelMap                           # noqa: E402

RES = 0.10                  # 0.1 m: 台阶 0.3/0.15 是整格, 同时邻域不会爆(0.05 m 下要几千个邻居)
X_LEN, Y_HALF = 200.0, 3.0
Z_BOT, Z_TOP = -0.8, 2.6
PITCH = 26.0
CENTERS = [16.0, 42.0, 68.0, 94.0, 120.0, 146.0, 172.0]


def build():
    nx = int(round(X_LEN / RES)) + 1
    ny = int(round(2 * Y_HALF / RES)) + 1
    nz = int(round((Z_TOP - Z_BOT) / RES)) + 1
    origin = np.array([0.0, -Y_HALF, Z_BOT])
    xs = origin[0] + np.arange(nx) * RES
    ys = origin[1] + np.arange(ny) * RES
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    h = np.zeros((nx, ny), np.float32)          # 面高度(0 = 原始地面)
    void = np.zeros((nx, ny), bool)             # 该列地面被挖掉(桥/沟)
    info = []

    def block(x0, x1, y0, y1):
        return (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)

    # --- 3 直线台阶: 5 级上 + 1 m 平台 + 5 级下 ---
    m = block(14.0, 18.0, -1.2, 1.2)
    k_up = np.floor((X - 14.0) / 0.3 + 1e-6)                    # 上: x 14.0~15.5 → 0.15~0.75
    k_dn = np.floor((X - 16.5) / 0.3 + 1e-6)                    # 下: x 16.5~18.0 → 0.60~0.00
    prof = np.where(X < 15.5, 0.15 * (k_up + 1),
                    np.where(X < 16.5, 0.75, 0.75 - 0.15 * (k_dn + 1)))
    h[m] = np.clip(prof, 0.0, None)[m]
    info.append(dict(name='3_直线台阶', center=16.0, size='4.0×2.4 m, 5 上+平台+5 下', peak=0.75))

    # --- 4 绕桩: 5 根, 间距 1.1, 交替左右 ---
    for i in range(5):
        px = 42.0 + (i - 2) * 1.1
        py = 0.5 if i % 2 == 0 else -0.5
        # 桩用比体素略大的半径保证 "碰桩" 在 0.05 m 格上可见
        m = np.hypot(X - px, Y - py) <= 0.05
        h[m] = 1.0
    info.append(dict(name='4_绕桩', center=42.0, size='5 根 / 间距 1.1 m', peak=1.0))

    # --- 5 连续斜坡: 15°, 7.4 m 上+下 ---
    m = block(64.3, 71.7, -1.2, 1.2)
    d = np.abs(X - 68.0)
    h[m] = (np.tan(np.radians(15)) * (3.7 - d))[m]
    info.append(dict(name='5_连续斜坡', center=68.0, size='7.4×2.4 m / 15°', peak=0.99))

    # --- 6 独木桥: 3 m×0.5 m, 桥面高出平地 0.1 m(不挖沟) ---
    deck = block(92.5, 95.5, -0.25, 0.25)
    h[deck] = 0.1
    info.append(dict(name='6_独木桥', center=94.0, size='3.0×0.5 m, 面高 0.1 m', peak=0.1))

    # --- 7 螺旋台阶: 5.04×3.0 m 半圆 6 上 + 平台 + 6 下, 步高 0.15, 中间有中柱 ---
    # 弧心抬到 y=1.26: 让半圆(半径 2.52)正好落在 ±1.5 m 车道内, 两侧不留能侧身过的缝
    R_out, R_in, cx, cy = 2.52, 1.02, 120.0, 1.26      # 外径 5.04 m, 踏面宽 1.5 m
    dx, dy = X - cx, Y - cy
    r = np.hypot(dx, dy)
    ang = (np.degrees(np.arctan2(dy, dx)) + 360.0) % 360.0     # 0..360, 半圆取 180~360
    on_arc = (r >= R_in) & (r <= R_out) & (ang >= 180.0) & (ang < 360.0)
    n = 13.0                                                    # 6 上 + 1 平台 + 6 下
    sect = np.clip(((ang - 180.0) / (180.0 / n)).astype(int), 0, int(n) - 1)
    lv = np.minimum(sect + 1, n - 1 - sect)                     # 0..6..0
    h[on_arc] = (0.15 * lv)[on_arc]
    h[r < R_in] = 1.2                                           # 中柱: 逼着走螺旋, 不能切内圈
    info.append(dict(name='7_螺旋台阶', center=120.0, size='5.04×3.0 m, 踏面 1.5 m, 6 上+平台+6 下',
                     peak=0.9))

    # --- 10 对称斜坡: 20°, 左右对称屋脊 ---
    m = block(144.5, 147.5, -1.5, 1.5)
    h[m] = (1.5 * np.tan(np.radians(20)) * np.clip(1 - np.abs(Y) / 1.5, 0, 1))[m]
    info.append(dict(name='10_对称斜坡', center=146.0, size='3.0×3.0 m / 20°', peak=0.55))

    # --- 7b S 弯桥: 0.5 m 宽 S 形窄桥(两个反向圆弧), 桥面高出平地 0.1 m ---
    m = block(167.5, 176.5, -1.6, 1.6)
    yc = 0.85 * np.sin(2 * np.pi * (X - 167.5) / 4.5)          # 幅度 0.85 m, 一个完整 S
    deck = m & (np.abs(Y - yc) <= 0.25)
    h[deck] = 0.1
    info.append(dict(name='7b_S弯桥', center=172.0, size='9.0 m × 0.5 m, 面高 0.1 m', peak=0.1))

    # --- 组装体素 ---
    grid = np.zeros((nx, ny, nz), np.uint8)
    k_floor_lo = int(round((-0.3 - Z_BOT) / RES))
    k_floor_hi = int(round((0.0 - Z_BOT) / RES))
    grid[:, :, k_floor_lo:k_floor_hi] = (~void)[:, :, None]
    k_pit_lo = int(round((-0.6 - Z_BOT) / RES))
    k_pit_hi = int(round((-0.45 - Z_BOT) / RES))
    grid[:, :, k_pit_lo:k_pit_hi] |= void[:, :, None]          # 沟底
    for k in range(k_floor_hi, nz):
        zz = Z_BOT + k * RES
        grid[:, :, k] |= (h > zz + 1e-9)
    # --- 赛道两侧路缘: 障碍必须正面通过, 不能从旁边平地绕过去(真实比赛赛道宽 2.4~3 m) ---
    lane = np.full_like(X, 1.5)                                # 车道 3 m 宽(障碍按规格占满)
    curb = (np.abs(Y) > lane) & (np.abs(Y) <= lane + 0.3)
    for k in range(k_floor_hi, min(nz, k_floor_hi + int(0.4 / RES))):
        grid[:, :, k] |= curb
    info.append(dict(name='赛道路缘', center=100.0, size=f'两侧 ±{lane} m, 高 0.4 m', peak=0.4))
    return VoxelMap(grid, RES, origin, 'map'), info, h, xs, ys


def render(vmap, info, h, xs, ys, out_dir):
    from PIL import Image, ImageDraw, ImageFont
    os.makedirs(out_dir, exist_ok=True)
    font = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
    f = ImageFont.truetype(font, 22)
    # 俯视: 分段(每段 50 m), 高度着色
    seg = 50.0
    n_seg = int(X_LEN / seg)
    nxj = int(seg / RES)
    strip = Image.new('RGB', (1000, 260 * n_seg), (255, 255, 255))
    d0 = ImageDraw.Draw(strip)
    for s in range(n_seg):
        part = h[s * nxj:(s + 1) * nxj, :]
        norm = np.clip(part.T[::-1] / max(0.05, h.max()), 0, 1)
        rgb = np.stack([255 * norm + 60 * (1 - norm), 220 * (1 - norm) + 80 * norm,
                        80 * (1 - norm)], -1).astype(np.uint8)
        tile = Image.fromarray(rgb).resize((1000, 200), Image.NEAREST)
        y0 = s * 260 + 40
        strip.paste(tile, (0, y0))
        d0.text((8, s * 260 + 8), f'{s * seg:.0f} ~ {(s + 1) * seg:.0f} m  (每格 10 px 纵向放大)',
                font=f, fill=(0, 0, 0))
        for it in info:
            if s * seg <= it['center'] < (s + 1) * seg:
                px = (it['center'] - s * seg) / seg * 1000
                d0.line([px, y0, px, y0 + 200], fill=(0, 0, 0), width=1)
                d0.text((px + 3, y0 + 4), it['name'], font=f, fill=(0, 0, 0))
    strip.save(os.path.join(out_dir, 'course_top.png'))
    # 侧视: 中线剖面
    j0 = int((0.0 - ys[0]) / RES)
    prof = h[:, j0]
    prof_img = Image.new('RGB', (2000, 300), (255, 255, 255))
    d = ImageDraw.Draw(prof_img)
    pts = [(i / (len(prof) - 1) * 2000, 260 - float(prof[i]) * 200) for i in range(0, len(prof), 4)]
    d.line(pts, fill=(20, 90, 255), width=3)
    d.line([0, 260, 2000, 260], fill=(0, 0, 0), width=2)
    for it in info:
        px = it['center'] / X_LEN * 2000
        d.line([px, 40, px, 260], fill=(200, 200, 200), width=1)
        d.text((px + 3, 44), it['name'].split('_')[-1], font=f, fill=(0, 0, 0))
    d.text((10, 8), '中线纵向剖面(蓝=行走面高度, 黑=地面)', font=f, fill=(0, 0, 0))
    prof_img.save(os.path.join(out_dir, 'course_profile.png'))
    # 3D: 每个障碍一张特写
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.sans-serif'] = ['Noto Sans CJK JP', 'Noto Sans CJK SC', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    void = np.zeros(h.shape, bool)   # 本次不挖沟, 保留变量便于以后加
    k_floor_lo = int(round((-0.3 - Z_BOT) / RES))
    void |= (vmap.grid[:, :, k_floor_lo] == 0)   # 地板层缺失的地方 = 沟
    shown = np.where(void, -0.5, h)            # 把沟画出来, 不然独木桥/S 弯桥看不出悬空
    fig = plt.figure(figsize=(20, 9))
    for k, it in enumerate(info):
        c = it['center']
        i0, i1 = int(max(0, (c - 5.0) / RES)), int(min(X_LEN / RES, (c + 5.0) / RES))
        ax = fig.add_subplot(2, 4, k + 1, projection='3d')
        step = 1                                    # 全分辨率, 不然弧线/台阶会被采样糊掉
        Xs, Ys = np.meshgrid(xs[i0:i1:step], ys[::step], indexing='ij')
        Zs = shown[i0:i1:step, ::step]
        ax.plot_surface(Xs, Ys, Zs, cmap='terrain', linewidth=0, antialiased=False)
        ax.set_box_aspect((10.0, 2 * Y_HALF, 3.0))
        ax.set_zlim(-0.6, 1.2)
        ax.set_title(f"{it['name']}  {it['size']}", fontsize=11)
        ax.set_xlabel('x (m)', fontsize=8)
        ax.set_ylabel('y (m)', fontsize=8)
        ax.tick_params(labelsize=7)
    fig.suptitle('200 m 障碍赛道 · 每个障碍 10 m 视窗(按人形机器人运动会 100 m 越障赛规格)', fontsize=14)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(os.path.join(out_dir, 'course_3d.png'), dpi=110)
    plt.close(fig)

    # 螺旋台阶 / S 弯桥 全分辨率特写
    fig = plt.figure(figsize=(16, 9))
    for k, (c, name) in enumerate(((120.0, '7_螺旋台阶(5.04×3.0 m, 踏面 1.5 m, 中柱)'),
                                   (172.0, '7b_S 弯桥(0.5 m 宽, 面高 0.1 m)'))):
        i0, i1 = int((c - 4.0) / RES), int((c + 4.0) / RES)
        ax = fig.add_subplot(2, 2, k * 2 + 1, projection='3d')
        Xs, Ys = np.meshgrid(xs[i0:i1], ys, indexing='ij')
        ax.plot_surface(Xs, Ys, np.maximum(h[i0:i1, :], 0), cmap='terrain',
                        linewidth=0, antialiased=False, shade=True)
        ax.set_box_aspect((8, 6, 1.5))
        ax.set_zlim(0, 1.4)
        ax.set_title(name)
        ax.set_xlabel('x (m)')
        ax.set_ylabel('y (m)')
        ax2 = fig.add_subplot(2, 2, k * 2 + 2)
        j0 = int((0.0 - ys[0]) / RES)
        ax2.plot(xs[i0:i1], h[i0:i1, j0] * 1000)
        ax2.axhline(0, color='k', lw=.8)
        ax2.set_xlabel('x (m)')
        ax2.set_ylabel('高 (mm)')
        ax2.grid(alpha=.3)
        ax2.set_title('中线剖面 (每格 50 mm)')
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, 'spiral_sbridge_detail.png'), dpi=110)
    plt.close(fig)

    # 整条赛道的实体总图(高度夸张 ×6, 否则 1 m 障碍在 200 m 长度上看不见)
    exagg = 6.0
    fig = plt.figure(figsize=(20, 9))
    ax = fig.add_subplot(111, projection='3d')
    step = 6
    Xs, Ys = np.meshgrid(xs[::step], ys[::step], indexing='ij')
    Zs = np.maximum(h[::step, ::step], 0) * exagg
    ax.plot_surface(Xs, Ys, Zs, cmap='terrain', linewidth=0, antialiased=False,
                    rstride=1, cstride=1, shade=True)
    ax.set_box_aspect((40.0, 4.0, 5.0))              # 只压长度, 让高度看得出来
    ax.set_zlim(0, 8.0)
    ax.set_xlabel('x (m)', labelpad=8)
    ax.set_ylabel('y (m)')
    ax.set_title(f'200 m 障碍赛道 · 实体模型(纵向 200 m, 高度夸张 ×{exagg:g})', fontsize=15)
    for it in info:
        ax.text(it['center'], 3.8, 0, it['name'].split('_')[-1], fontsize=9, ha='center', color='k')
    ax.view_init(elev=22, azim=-70)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, 'course_overview.png'), dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.expanduser('~/maps/course_200m'))
    ap.add_argument('--img', default='/home/yym/桌面/导航/g1_nav3d_demo/course')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    vmap, info, h, xs, ys = build()
    yaml_path = vmap.save(a.out)
    json.dump(dict(res=RES, length=X_LEN, pitch=PITCH, obstacles=info,
                   start=[2.0, 0.0, 0.05], goal=[198.0, 0.0, 0.05]),
              open(os.path.join(a.out, 'course.json'), 'w'), ensure_ascii=False, indent=2)
    render(vmap, info, h, xs, ys, a.img)
    print(vmap)
    for it in info:
        print(f"  x={it['center']:6.1f}  {it['name']:12s} {it['size']:28s} 最高 {it['peak']} m")
    print('地图:', yaml_path, '\n图:', a.img)


if __name__ == '__main__':
    main()
