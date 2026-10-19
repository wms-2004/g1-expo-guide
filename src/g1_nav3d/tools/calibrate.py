#!/usr/bin/env python3
"""把 G1 的实测尺寸/步态能力写进配置, 并当场验证"该上的上得去、该拦的拦得住"。

  # 1) 先看要量什么、怎么量(不改任何文件)
  /usr/bin/python3 tools/calibrate.py --show

  # 2) 量完写进去(--write 会先备份原配置)
  /usr/bin/python3 tools/calibrate.py --write \
      --step-up 0.16 --step-down 0.20 --foot-clearance 0.12 \
      --body-height 1.34 --leg-radius 0.14 --torso-radius 0.33 --head-radius 0.26 \
      --step-reach 0.55 --edge-margin 0.18

  # 3) 只验证当前配置(不写文件): 用合成台阶跑一遍"能不能上"
  /usr/bin/python3 tools/calibrate.py --verify

怎么量(建议两个人 + 卷尺 + 手机录像):
  步高 step_up      : 让 G1 原地上一级 15 cm 标准台阶, 录像看脚最高抬到哪, 取能稳定上的最大值
  下台阶 step_down  : 从一级台阶上走下来, 取不会"磕/扑"的最大落差
  抬脚净高 foot_clearance: 正常行走时脚底离地最低高度(录像逐帧看脚底与地面的最小间隙)
  身高 body_height  : 站直时头顶到脚底
  腿/躯干/头半径    : 卷尺量小腿最粗处 / 躯干+手臂外扩 / 头肩宽度的一半
  迈步够得着 step_reach: 站在台阶前不动下身, 只抬腿能踩到的最大水平距离
  边缘安全带 edge_margin: 平台边缘留多少才不会踩空(保守取 0.15~0.25)
"""
import argparse
import os
import shutil
import sys
import time


sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.params import DEFAULT, load_config                # noqa: E402
from g1_nav3d.planner3d import plan_path                        # noqa: E402
from g1_nav3d.scenes import Scene                               # noqa: E402


def _step_scene(height):
    s = Scene((12.0, 3.0))
    s.corridor(0.0, 3.0)
    s.cross_wall(6.0, 0.0, 3.0, height)
    return s.voxelmap()


def verify(robot, cost, quiet=False):
    """跑几组台阶, 看"配置说的能力"和"实际判出来的"是否一致。返回 (rows, 是否一致)。"""
    up = robot.step_up
    rows = []
    # Test a representable height inside the strict physical boundary. Exactly
    # .30m must be rejected when step_height_limit=.30, rather than advertised
    # as climbable by this older verification tool.
    import numpy as np
    limit=robot.step_height_limit
    safe=min(up,limit-1e-6) if limit>0 else up
    safe=max(.01,np.floor((safe+1e-9)/.1)*.1)
    cases=[(round(safe,3),True),(round(up+.15,3),False)]
    if limit>0:cases.append((round(limit,3),False))
    for h,want in cases:
        vm = _step_scene(h)
        p, info = plan_path(vm, (1.0, 1.5, 0.05), (11.0, 1.5, 0.05), robot, cost)
        ok = p is not None
        rows.append((h, want, ok, None if p is None else float(p[:, 2].max())))
        if not quiet:
            print(f'  {h:.2f} m 台阶: 期望{"能上" if want else "上不去"} -> '
                  f'实际{"能上" if ok else "上不去"}' +
                  ('' if p is None else f'(最高 z={p[:, 2].max():.2f} m)') +
                  (' ✓' if ok == want else ' ✗ 与配置不符'))
    return rows, all(r[1] == r[2] for r in rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--show', action='store_true', help='只打印测量方法')
    ap.add_argument('--verify', action='store_true', help='只验证当前配置')
    ap.add_argument('--write', action='store_true', help='把参数写进 config/nav3d_g1.yaml(先备份)')
    ap.add_argument('--config', default=DEFAULT)
    for k in ('step-up', 'step-down', 'foot-clearance', 'body-height', 'safety-margin',
              'leg-radius', 'torso-radius', 'head-radius', 'step-reach', 'edge-margin',
              'support-xy-radius'):
        ap.add_argument('--' + k, type=float)
    a = ap.parse_args()
    if a.show or not (a.write or a.verify):
        print(__doc__)
        if not (a.write or a.verify):
            return

    if a.write:
        import yaml
        cfg = yaml.safe_load(open(a.config))
        r = cfg.setdefault('robot', {})
        m = {'step_up': a.step_up, 'step_down': a.step_down, 'foot_clearance': a.foot_clearance,
             'body_height': a.body_height, 'safety_margin': a.safety_margin,
             'step_reach': a.step_reach, 'edge_margin': a.edge_margin,
             'support_xy_radius': a.support_xy_radius}
        for k, v in m.items():
            if v is not None:
                print(f'  {k}: {r.get(k)} -> {v}')
                r[k] = v
        segs = list(r.get('body_segments') or [])
        if segs:
            if a.leg_radius is not None:
                segs[0][2] = a.leg_radius
            if a.torso_radius is not None:
                segs[1][2] = a.torso_radius
            if a.head_radius is not None:
                segs[2][2] = a.head_radius
            if a.body_height is not None:
                segs[1][1] = round(a.body_height - 0.30, 3)
                segs[2][1] = a.body_height
            r['body_segments'] = segs
            print('  body_segments =', segs)
        bak = a.config + '.bak-' + time.strftime('%Y%m%d_%H%M%S')
        shutil.copy2(a.config, bak)
        yaml.safe_dump(cfg, open(a.config, 'w'), sort_keys=False, allow_unicode=True)
        print(f'已写入 {a.config}(备份 {os.path.basename(bak)})')

    cfg = load_config(a.config)
    print('\n用这份配置验证一遍:')
    _, ok = verify(cfg['robot_model'], cfg['cost_model'])
    print('配置自洽 ✓' if ok else '⚠ 配置与判据不一致, 检查 step_up / 体素分辨率')


if __name__ == '__main__':
    main()
