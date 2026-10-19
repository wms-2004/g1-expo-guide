#!/usr/bin/env python3
"""把 OctoMap .bt 发成两条 PointCloud2(占据 / 已知自由), 用 RViz 边转边看。

  /usr/bin/python3 tools/publish_octomap.py --bt ~/maps/map1_ok_free.bt
  # 另开一个终端: ros2 run rviz2 rviz2 -d <包>/rviz/octomap_view.rviz

为什么不用 octomap_rviz_plugins: 那个包要额外装; 发点云零依赖, 而且能自己上色
(红=占据 蓝=自由 黑=未知), 转起来就能看清三态体积的形状。
"""
import argparse
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.voxelmap import OCTOMAP_DEPTH, OCTOMAP_MAX_VAL, read_octomap_bt  # noqa: E402


def read_leaves_with_state(path):
    """-> (state(N,), level(N,), cube_lower_index(N,3))  state: 2=占据 1=自由"""
    raw = open(os.path.expanduser(path), 'rb').read()
    pos = raw.index(b'data\n') + 5
    data, out, stack, q = raw[pos:], [], [(0, 0, 0, 0)], 0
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
            else:
                out.append((b, L + 1, *c))
        stack += [(L + 1, *c) for c in reversed(kids)]
    st = np.array([o[0] for o in out], np.uint8)
    lv = np.array([o[1] for o in out], np.int64)
    side = (1 << (OCTOMAP_DEPTH - lv))
    lo = np.array([o[2:] for o in out], np.int64) * side[:, None]
    return st, lv, lo, side


def leaves_to_points(st, lv, lo, side, res, ceil_pts=400000, seed=0):
    """每个叶取一些采样点(大叶多采几个点, 才能看见"块"而不是一个点)。"""
    rng = np.random.default_rng(seed)
    out = {}
    for state, color in ((2, (255, 60, 50)), (1, (60, 130, 230))):
        sel = np.nonzero(st == state)[0]
        if not len(sel):
            out[state] = (np.zeros((0, 3)), np.zeros((0, 3), np.uint8))
            continue
        order = np.argsort(side[sel])[::-1]                 # 大叶优先, 别被细叶淹没
        sel = sel[order]
        n = np.clip((side[sel] * res / 0.2).astype(int), 1, 4)   # 0.2 m 一个采样 -> 最多 4^3
        chunks = []
        for k, idx in enumerate(sel):
            m = int(n[k])
            g = np.stack(np.meshgrid(*[np.linspace(0.1, 0.9, m)] * 3, indexing='ij'), -1)
            g = g.reshape(-1, 3) * side[idx] + lo[idx] - OCTOMAP_MAX_VAL
            chunks.append(g * res)
        p = np.vstack(chunks)
        if len(p) > ceil_pts:
            p = p[rng.choice(len(p), ceil_pts, replace=False)]
        out[state] = (p, np.tile(np.array(color, np.uint8), (len(p), 1)))
        print(f'  {"占据" if state == 2 else "已知自由"}: {len(sel)} 个叶 -> {len(p)} 个点')
    return out


def make_cloud(header, pts, rgb):
    rgb32 = (rgb[:, 0].astype(np.uint32) << 16) | (rgb[:, 1].astype(np.uint32) << 8) | rgb[:, 2]
    rec = np.empty(len(pts), dtype=[('x', 'f4'), ('y', 'f4'), ('z', 'f4'), ('rgb', 'f4')])
    rec['x'], rec['y'], rec['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
    rec['rgb'] = rgb32.view(np.float32)
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate(('x', 'y', 'z', 'rgb'))]
    msg = PointCloud2()
    msg.header = header
    msg.height, msg.width = 1, len(rec)
    msg.fields, msg.is_bigendian, msg.point_step = fields, False, 16
    msg.row_step, msg.is_dense = 16 * len(rec), True
    msg.data = rec.tobytes()
    return msg


class Pub(Node):
    def __init__(self, a):
        super().__init__('octomap_publisher')
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub_occ = self.create_publisher(PointCloud2, '/octomap/occupied', qos)
        self.pub_free = self.create_publisher(PointCloud2, '/octomap/free', qos)
        t0 = time.time()
        st, lv, lo, side = read_leaves_with_state(a.bt)
        print(f'{os.path.basename(a.bt)}: 叶 {len(st)} 个 (占据 {int((st == 2).sum())}, '
              f'自由 {int((st == 1).sum())}), 解析 {time.time() - t0:.1f} s')
        by_state = leaves_to_points(st, lv, lo, side, a.res, ceil_pts=a.max_points)
        self.msgs = {}
        for state, pub in ((2, self.pub_occ), (1, self.pub_free)):
            pts, rgb = by_state[state]
            if a.z_max > a.z_min and len(pts):
                m = (pts[:, 2] >= a.z_min) & (pts[:, 2] <= a.z_max)
                pts, rgb = pts[m], rgb[m]
            h = PointCloud2().header
            h.frame_id = a.frame_id
            h.stamp = self.get_clock().now().to_msg()
            self.msgs[state] = make_cloud(h, pts, rgb)
            pub.publish(self.msgs[state])
        self.create_timer(5.0, self.republish)               # 后连上来的 RViz 也能收到
        print(f'已发 /octomap/occupied({self.msgs[2].width} 点, 红) 与 '
              f'/octomap/free({self.msgs[1].width} 点, 蓝), frame={a.frame_id}; 每 5 s 重发')

    def republish(self):
        for state, pub in ((2, self.pub_occ), (1, self.pub_free)):
            self.msgs[state].header.stamp = self.get_clock().now().to_msg()
            pub.publish(self.msgs[state])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bt', required=True)
    ap.add_argument('--frame-id', default='map')
    ap.add_argument('--max-points', type=int, default=400000, help='每类最多发多少点')
    ap.add_argument('--z-min', type=float, default=-1e9)
    ap.add_argument('--z-max', type=float, default=1e9)
    ap.add_argument('--res', type=float, default=0.0, help='0 = 从 .bt 文件头读')
    a = ap.parse_args()
    if not a.res:
        _, res, _, _ = read_octomap_bt(a.bt)
        a.res = res
    rclpy.init()
    node = Pub(a)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
