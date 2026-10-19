#!/usr/bin/env python3
"""网页版 3D 体素地图查看 + 起终点选择 + 路径规划(不需要 rosbridge / 不需要装任何东西)。

  /usr/bin/python3 tools/web_viewer.py --map ~/maps/xxx.yaml --port 8088
  浏览器打开 http://localhost:8088

和 RViz 那套是同一个规划核心(plan_path + 同一份 config/nav3d_g1.yaml 参数),
所以网页上看到的路径就是机器人上会跑的那条; 只读地图, 不会改任何文件。
"""
import argparse
import json
import os
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.params import load_config                        # noqa: E402
from g1_nav3d.planner3d import path_clearance, plan_path       # noqa: E402
from g1_nav3d.voxelmap import VoxelMap                         # noqa: E402

WEB_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'web')
# 高度场抽稀后最多多少格(控住网页大小/画布帧率): 200 m 赛道 2001×61 会抽到 0.2 m, 约 3 万格
MAX_CELLS = 60000


class Viewer:
    def __init__(self, map_yaml, config=None, start=None, goal=None):
        t0 = time.time()
        self.vm = VoxelMap.load(map_yaml)
        self.cfg = load_config(config)
        self._walkable = None
        self.robot, self.cost = self.cfg['robot_model'], self.cfg['cost_model']
        nx, ny, nz = self.vm.grid.shape
        stride = max(1, int(np.ceil(np.sqrt(nx * ny / MAX_CELLS))))
        zs = self.vm.origin[2] + (np.arange(nz) + 1) * self.vm.res      # 每格顶面高度
        has = self.vm.grid.any(axis=2)
        ktop = nz - 1 - np.argmax(self.vm.grid[:, :, ::-1], axis=2)
        zfull = np.where(has, zs[ktop], -np.inf).astype(np.float32)     # 每列最高面(俯视高度场)
        nx_c, ny_c = int(np.ceil(nx / stride)), int(np.ceil(ny / stride))
        pad = np.full((nx_c * stride, ny_c * stride), -np.inf, np.float32)
        pad[:nx, :ny] = zfull
        top = np.full((nx_c, ny_c), -np.inf, np.float32)
        for a in range(stride):                                        # 块内取最高面(抽稀)
            for b in range(stride):
                top = np.maximum(top, pad[a::stride, b::stride])
        top[~np.isfinite(top)] = np.nan
        self.height = top
        v = top[np.isfinite(top)]
        self.meta = dict(shape=list(self.vm.shape), res=self.vm.res,
                         origin=[float(x) for x in self.vm.origin],
                         bounds=[[float(x) for x in b] for b in self.vm.bounds],
                         occupied=int(self.vm.grid.sum()), stride=int(stride),
                         nx=int(top.shape[0]), ny=int(top.shape[1]),
                         zlo=float(np.percentile(v, 1)) if len(v) else 0.0,
                         zhi=float(np.percentile(v, 99)) if len(v) else 1.0,
                         default_start=list(start or self._auto_point()),
                         default_goal=list(goal or self._auto_point(far=True)),
                         load_seconds=round(time.time() - t0, 2))
        print(f'载入 {map_yaml}: {self.vm} , 网页高度场 '
              f'{top.shape[0]}×{top.shape[1]}(抽稀 {stride}), {self.meta["load_seconds"]} s')

    def _auto_point(self, far=False):
        """默认起终点: 地图里最靠两端的两块可通行区域中心。"""
        occ = self.vm.grid.any(axis=2)
        idx = np.argwhere(occ)
        if not len(idx):
            return [0.0, 0.0, 0.0]
        order = np.argsort(idx[:, 0] * (1 if far else -1))
        k = int(order[len(order) // 10])
        c = self.vm.idx_to_world([idx[k, 0], idx[k, 1], 0])
        return [float(c[0]), float(c[1]), 0.0]

    def plan(self, start, goal):
        t0 = time.time()
        s = self._snap(start)
        g = self._snap(goal)
        p, info = plan_path(self.vm, [s[0], s[1], self._ground(s)],
                            [g[0], g[1], self._ground(g)],
                            self.robot, self.cost,
                            max_nodes=self.cfg['planner']['max_nodes'])
        out = dict(ok=p is not None, seconds=round(time.time() - t0, 2),
                   start=[round(float(s[0]), 2), round(float(s[1]), 2)],
                   goal=[round(float(g[0]), 2), round(float(g[1]), 2)],
                   snapped=bool(np.hypot(s[0] - start[0], s[1] - start[1]) > 0.3 or
                                np.hypot(g[0] - goal[0], g[1] - goal[1]) > 0.3))
        if p is None:
            out['reason'] = str(info)
            return out
        out.update(waypoints=[[float(a), float(b), float(c)] for a, b, c in p],
                   length=float(info['length']), zmax=float(p[:, 2].max()),
                   nodes=int(info['nodes']), clearance=float(path_clearance(p, self.vm, self.robot)))
        return out

    def _snap(self, xy, radius=6.0):
        """点在图上"差一点"时, 吸附到最近的可通行(能站)体素中心 —— 免得差一格就报无解。"""
        if self._walkable is None:
            from g1_nav3d.planner3d import build_layers
            lay = build_layers(self.vm, self.robot, self.cost)
            self._walkable = lay.traversable.any(axis=2)          # (nx,ny) 俯视
            lay = None
        m = self._walkable
        i, j = self.vm.world_to_idx([xy[0], xy[1], 0.0])[:2]
        r = int(round(radius / self.vm.res))
        x0, x1 = max(0, i - r), min(m.shape[0], i + r + 1)
        y0, y1 = max(0, j - r), min(m.shape[1], j + r + 1)
        sub = m[x0:x1, y0:y1]
        if sub.any():
            ii, jj = np.nonzero(sub)
            k = int(np.argmin((ii + x0 - i) ** 2 + (jj + y0 - j) ** 2))
            return self.vm.idx_to_world([ii[k] + x0, jj[k] + y0, 0])[:2]
        return np.asarray(xy, float)

    def _ground(self, xy):
        i, j = self.vm.world_to_idx([xy[0], xy[1], 0.0])[:2]
        i, j = int(np.clip(i, 0, self.vm.shape[0] - 1)), int(np.clip(j, 0, self.vm.shape[1] - 1))
        col = np.nonzero(self.vm.grid[i, j])[0]
        return float(self.vm.origin[2] + (col.max() + 1) * self.vm.res) if len(col) else 0.0


def make_handler(viewer):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype, extra=None):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            if u.path in ('/', '/index.html'):
                p = os.path.join(WEB_DIR, 'index.html')
                self._send(200, open(p, 'rb').read(), 'text/html; charset=utf-8')
            elif u.path == '/api/meta':
                self._send(200, json.dumps(viewer.meta).encode(), 'application/json')
            elif u.path == '/api/height':
                body = viewer.height.tobytes()                         # float32 行优先(nx,ny)
                self._send(200, body, 'application/octet-stream')
            elif u.path == '/api/plan':
                q = parse_qs(u.query)
                try:
                    s = [float(v) for v in q['start'][0].split(',')]
                    g = [float(v) for v in q['goal'][0].split(',')]
                    out = viewer.plan(s, g)
                    code = 200
                except Exception as e:                        # 参数不对也要给个干净的报错
                    out, code = dict(ok=False, reason=f'参数错误: {e}'), 400
                self._send(code, json.dumps(out).encode(), 'application/json')
            else:
                self._send(404, b'not found', 'text/plain')

    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--config', default=None)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8088)
    ap.add_argument('--start', nargs=2, type=float)
    ap.add_argument('--goal', nargs=2, type=float)
    a = ap.parse_args()
    viewer = Viewer(a.map, a.config, a.start, a.goal)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(viewer))
    print(f'打开 http://{a.host}:{a.port}  (Ctrl-C 结束)')
    srv.serve_forever()


if __name__ == '__main__':
    main()
