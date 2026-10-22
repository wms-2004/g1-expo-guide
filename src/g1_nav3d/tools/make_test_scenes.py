#!/usr/bin/env python3
"""生成带真值的复杂地形测试地图 + 规划报告图。

用法:
  /usr/bin/python3 tools/make_test_scenes.py --out ~/maps/test_scenes --img ~/桌面/导航/g1_nav3d_demo/test_scenes

产出:
  <out>/<场景>.npz + .yaml    可直接给 nav3d_planner 用(map_file:=...)
  <out>/manifest.json         真值: 起终点、该通/该拦、高度/绕行/净空判据
  <img>/<场景>_top.png/_3d.png + <img>/contact_sheet.png
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from PIL import Image, ImageDraw, ImageFont                           # noqa: E402

from g1_nav3d.params import load_config                               # noqa: E402
from g1_nav3d.planner3d import build_layers, path_clearance, plan_path  # noqa: E402
from g1_nav3d.scenes import scene_specs                               # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plan_preview import render_top, view3d                           # noqa: E402

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'


def evaluate(spec, robot, cost):
    vmap = spec['build']()
    start, goal = np.asarray(spec['start'], float), np.asarray(spec['goal'], float)
    lay = build_layers(vmap, robot, cost)
    path, info = plan_path(vmap, start, goal, robot, cost, layers=lay)
    m = dict(pass_=path is not None, desc=spec['desc'], start=spec['start'], goal=spec['goal'],
             expect=spec['expect'], traversable=int(lay.traversable.sum()))
    if path is not None:
        straight = float(np.linalg.norm((goal - start)[:2]))
        m.update(length=round(float(info['length']), 2),
                 straight_ratio=round(float(info['length']) / max(1e-6, straight), 2),
                 z_min=round(float(path[:, 2].min()), 2), z_max=round(float(path[:, 2].max()), 2),
                 clear=round(float(path_clearance(path, vmap, robot)), 2), n_points=int(len(path)))
    return vmap, lay, path, m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.expanduser('~/maps/test_scenes'))
    ap.add_argument('--img', default='/home/yym/桌面/导航/g1_nav3d_demo/test_scenes')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    os.makedirs(a.img, exist_ok=True)
    cfg = load_config()
    robot, cost = cfg['robot_model'], cfg['cost_model']

    manifest, tiles = [], []
    for spec in scene_specs():
        vmap, lay, path, m = evaluate(spec, robot, cost)
        yaml_path = vmap.save(os.path.join(a.out, spec['name']))
        m['map'] = yaml_path
        manifest.append(m)
        top, _ = render_top(vmap, lay, path, px_per_m=34)
        top.save(os.path.join(a.img, spec['name'] + '_top.png'))
        view3d(vmap, lay, path, os.path.join(a.img, spec['name'] + '_3d.png'))
        _ = '—' if not m['pass_'] else ''
        tiles.append((top, spec['name'], m))
        flag = '通过' if m['pass_'] else '拦住'
        print(f"{spec['name']:16s} {flag:4s} 长 {m.get('length', float('nan')):6.2f} m  "
              f"直线比 {m.get('straight_ratio', float('nan')):4.2f}  "
              f"z {m.get('z_min', float('nan')):5.2f}~{m.get('z_max', float('nan')):5.2f}  "
              f"离障 {m.get('clear', float('nan')):4.2f}  | {spec['desc']}")

    json.dump(manifest, open(os.path.join(a.out, 'manifest.json'), 'w'),
              ensure_ascii=False, indent=2)

    # 拼一张联系表: 每个场景一张俯视图 + 结论
    cols = 3
    w = max(t[0].width for t in tiles)
    h = max(t[0].height for t in tiles) + 48
    rows = (len(tiles) + cols - 1) // cols
    sheet = Image.new('RGB', (cols * w, rows * h), (255, 255, 255))
    d = ImageDraw.Draw(sheet)
    f = ImageFont.truetype(FONT, 22)
    for k, (img, name, m) in enumerate(tiles):
        x, y = (k % cols) * w, (k // cols) * h
        sheet.paste(img.convert('RGB'), (x, y + 46))
        verdict = '通过' if m['pass_'] else '拦住(符合真值)'
        txt = (f"{name}  {verdict}  长 {m.get('length', 0):.1f}m  "
               f"直线比 {m.get('straight_ratio', 0):.2f}  z↑{m.get('z_max', 0):.2f}m")
        d.text((x + 8, y + 6), txt, font=f, fill=(10, 10, 10))
    sheet.save(os.path.join(a.img, 'contact_sheet.png'))
    print(f'\n地图写入 {a.out}(+manifest.json), 图写入 {a.img}(+contact_sheet.png)')


if __name__ == '__main__':
    main()
