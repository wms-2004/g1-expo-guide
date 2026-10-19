#!/usr/bin/env python3
"""RViz 里直接编辑 3D 体素图(替代阿杰那套 Qt/VTK GUI)。

用法:
  1) 启动: ros2 run g1_nav3d nav3d_map_edit --ros-args -p map_file:=$HOME/maps/xxx.yaml
     或跟着 launch 一起起来(launch 里 edit:=true)
  2) RViz 工具栏点 "Publish Point", 在地图上点一下 -> 当前模式(默认 block)生效
  3) 切换模式: ros2 topic pub -1 /nav3d/edit_cmd std_msgs/String "data: free"
     (block=划禁行, free=擦掉点云噪声/幻影障碍, undo=撤上一笔, clear=全清, save=存盘, list=打印)
  4) 编辑结果实时发给规划节点(和规划节点共用 /nav3d/blocked_zones、/nav3d/free_zones),
     不改静态地图文件; save 只存"编辑记录", 下次 -p edit_file:=... 自动重放。
"""
from __future__ import annotations

import os

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray


class MapEdit(Node):
    def __init__(self):
        super().__init__('nav3d_map_edit')
        self.declare_parameter('map_file', '')
        self.declare_parameter('edit_file', '')
        self.declare_parameter('click_topic', '/clicked_point')
        self.declare_parameter('mode', 'block')             # block | free
        self.declare_parameter('radius', 0.5)               # 单击划出的方框边长 m
        self.declare_parameter('height', 1.6)               # 方框高度 m
        self.declare_parameter('frame_id', 'map')
        self.mode = str(self.get_parameter('mode').value)
        self.ops = []
        self.edit_file = self.get_parameter('edit_file').value
        if not self.edit_file and self.get_parameter('map_file').value:
            self.edit_file = os.path.splitext(self.get_parameter('map_file').value)[0] + '_edits.yaml'
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub_block = self.create_publisher(MarkerArray, '/nav3d/blocked_zones', qos)
        self.pub_free = self.create_publisher(MarkerArray, '/nav3d/free_zones', qos)
        self.pub_dbg = self.create_publisher(MarkerArray, '/nav3d/edit_markers', 1)
        self.create_subscription(PointStamped, self.get_parameter('click_topic').value,
                                 self.on_click, 1)
        # volatile + 锁存都订: `ros2 topic pub`(默认 volatile)和带锁存的工具都能下命令
        qos_vol = QoSProfile(depth=8, durability=QoSDurabilityPolicy.VOLATILE,
                             reliability=QoSReliabilityPolicy.RELIABLE)
        for q in (qos_vol, qos):
            self.create_subscription(String, '/nav3d/edit_cmd', self.on_cmd, q)
        if self.edit_file and os.path.exists(os.path.expanduser(self.edit_file)):
            self.load()
        self.publish_zones()
        self.get_logger().info(
            f'地图编辑就绪: 点 RViz "Publish Point" 画 {self.mode} 方框 '
            f'({self.get_parameter("radius").value} m 见方); '
            f'/nav3d/edit_cmd 可切 block/free/undo/clear/save/list; 记录文件 {self.edit_file or "(不存盘)"}')

    # ---------- 编辑动作 ----------
    def on_click(self, msg: PointStamped):
        c = [msg.point.x, msg.point.y, msg.point.z]
        self.add(self.mode, c)

    def on_cmd(self, msg: String):
        parts = msg.data.strip().split()
        cmd = parts[0].lower() if parts else ''
        if cmd in ('block', 'free'):
            self.mode = cmd
            self.get_logger().info(f'模式 -> {cmd}')
        elif cmd == 'undo':
            if self.ops:
                op = self.ops.pop()
                self.get_logger().info(f'撤销: {op["mode"]} @ {np.round(op["center"], 2).tolist()}')
                self.publish_zones()
        elif cmd == 'clear':
            self.ops = []
            self.publish_zones()
            self.get_logger().info('已清空所有编辑')
        elif cmd == 'save':
            self.save()
        elif cmd == 'list':
            for i, op in enumerate(self.ops):
                self.get_logger().info(f'  [{i}] {op["mode"]:5s} c={np.round(op["center"], 2)} '
                                       f's={np.round(op["size"], 2)}')
            self.get_logger().info(f'共 {len(self.ops)} 笔')
        else:
            self.get_logger().warn(f'不认识的命令 {cmd!r}; 可用: block/free/undo/clear/save/list')

    def add(self, mode, center):
        r = float(self.get_parameter('radius').value)
        h = float(self.get_parameter('height').value)
        self.ops.append(dict(mode=mode, center=[float(v) for v in center],
                             size=[r, r, h]))
        self.get_logger().info(f'{mode} @ {np.round(center, 2).tolist()} ({r}x{r}x{h} m), '
                               f'累计 {len(self.ops)} 笔')
        self.publish_zones()

    # ---------- 发布/持久化 ----------
    def publish_zones(self):
        for mode, pub in (('block', self.pub_block), ('free', self.pub_free)):
            arr = MarkerArray()
            n = 0
            for op in self.ops:
                if op['mode'] != mode:
                    continue
                m = Marker()
                m.header.frame_id = self.get_parameter('frame_id').value
                m.ns, m.id, m.type, m.action = f'nav3d_{mode}', n, Marker.CUBE, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = op['center']
                m.pose.orientation.w = 1.0
                m.scale.x, m.scale.y, m.scale.z = op['size']
                col = (1.0, 0.15, 0.15) if mode == 'block' else (0.1, 0.9, 0.2)
                m.color = ColorRGBA(r=col[0], g=col[1], b=col[2], a=0.45)
                arr.markers.append(m)
                n += 1
            pub.publish(arr)
        dbg = MarkerArray()                                  # 每笔编辑中心画个小球
        for i, op in enumerate(self.ops):
            s = Marker()
            s.header.frame_id = self.get_parameter('frame_id').value
            s.ns, s.id, s.type, s.action = 'nav3d_edit_dot', i, Marker.SPHERE, Marker.ADD
            s.pose.position.x, s.pose.position.y, s.pose.position.z = op['center']
            s.pose.orientation.w = 1.0
            s.scale.x = s.scale.y = s.scale.z = 0.12
            c = (1.0, 0.2, 0.2) if op['mode'] == 'block' else (0.2, 1.0, 0.3)
            s.color = ColorRGBA(r=c[0], g=c[1], b=c[2], a=1.0)
            dbg.markers.append(s)
        self.pub_dbg.publish(dbg)

    def save(self):
        if not self.edit_file:
            self.get_logger().warn('没配 edit_file, 不存盘')
            return
        p = os.path.expanduser(self.edit_file)
        yaml.safe_dump(dict(version=1, edits=self.ops), open(p, 'w'), sort_keys=False)
        self.get_logger().info(f'已存 {len(self.ops)} 笔编辑到 {p}')

    def load(self):
        cfg = yaml.safe_load(open(os.path.expanduser(self.edit_file))) or {}
        self.ops = cfg.get('edits', [])
        for op in self.ops:
            op['center'] = [float(v) for v in op['center']]
            op['size'] = [float(v) for v in op['size']]
        self.get_logger().info(f'载入 {len(self.ops)} 笔已有编辑')


def main():
    rclpy.init()
    node = MapEdit()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
