#!/usr/bin/env python3
"""把 3D 格栅(体素图)按**一个个方块**发出来看 —— 这才是字面意义的"3D 格栅图"。

  /usr/bin/python3 tools/show_voxels.py --map ~/maps/map1_nav.yaml --center 6.5 3.1 --size 24 24 3

发两个话题:
  /voxels/occupied   占据体素(红)     —— 地图里的 1
  /voxels/traversable 可通行体素(绿,半透明) —— build_layers 算出来的能站/能走的格子
RViz 里用 MarkerArray 显示, 左键拖就能转着看每个 0.2 m 的格子。
"""
import argparse
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from g1_nav3d.params import load_config                        # noqa: E402
from g1_nav3d.planner3d import build_layers                    # noqa: E402
from g1_nav3d.voxelmap import VoxelMap                         # noqa: E402


def cube_list(idx, origin, res, color, ns, mid, alpha=1.0, shrink=1.0, frame_id='map'):
    from geometry_msgs.msg import Point
    m = Marker()
    m.header.frame_id = frame_id
    m.pose.orientation.w = 1.0
    m.ns, m.id, m.type, m.action = ns, mid, Marker.CUBE_LIST, Marker.ADD
    m.scale.x = m.scale.y = m.scale.z = float(res) * shrink
    r, g, b = (float(color[0]), float(color[1]), float(color[2]))
    m.color = ColorRGBA(r=r, g=g, b=b, a=float(alpha))
    pts = origin + (idx + 0.5) * res
    m.points = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in pts]
    m.colors = [ColorRGBA(r=r, g=g, b=b, a=float(alpha)) for _ in range(len(idx))]
    return m


class Voxels(Node):
    def __init__(self, a):
        super().__init__('voxel_viewer')
        qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub_occ = self.create_publisher(MarkerArray, '/voxels/occupied', qos)
        self.pub_trav = self.create_publisher(MarkerArray, '/voxels/traversable', qos)
        self.pub_ground = self.create_publisher(MarkerArray,'/voxels/ground',qos)
        from nav_msgs.msg import OccupancyGrid
        self.pub_map = self.create_publisher(OccupancyGrid,'/terrain/map',qos)
        self.declare_parameter('mesh_band', 0.0)
        self.declare_parameter('map_file', a.map)
        vm = VoxelMap.load(a.map)
        print(f'载入地图 {a.map}; 查看窗口中心/尺寸使用地图内部坐标')
        self.view_frame = vm.frame_id
        if 'level_transform' in vm.meta:
            from scipy.spatial.transform import Rotation
            from geometry_msgs.msg import TransformStamped
            from tf2_ros import StaticTransformBroadcaster
            from g1_nav3d.terrain import validate_level_transform
            level = validate_level_transform(vm.meta['level_transform'])
            inverse = np.linalg.inv(level)
            self.view_frame = vm.frame_id+'_level'
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = vm.frame_id
            transform.child_frame_id = self.view_frame
            t,q = inverse[:3,3],Rotation.from_matrix(inverse[:3,:3]).as_quat()
            transform.transform.translation.x,transform.transform.translation.y,transform.transform.translation.z = map(float,t)
            transform.transform.rotation.x,transform.transform.rotation.y,transform.transform.rotation.z,transform.transform.rotation.w = map(float,q)
            self.static_tf = StaticTransformBroadcaster(self)
            self.static_tf.sendTransform(transform)
        cfg = load_config(getattr(a,'config',None))
        robot, cost = cfg['robot_model'],cfg['cost_model']
        c = np.asarray(a.center, float)
        half = np.asarray(a.size, float) / 2.0
        lo, hi = c - half, c + half
        i0 = np.clip(np.floor((lo - vm.origin) / vm.res).astype(int), 0, vm.shape)
        i1 = np.clip(np.ceil((hi - vm.origin) / vm.res).astype(int) + 1, 0, vm.shape)
        sub = VoxelMap(vm.grid[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]], vm.res,
                       vm.origin + i0 * vm.res, vm.frame_id, vm.meta,
                       None if vm.ground_height is None else vm.ground_height[i0[0]:i1[0],i0[1]:i1[1]])
        print(f'裁剪 {sub.shape} ({[round(v, 1) for v in sub.stats()["extent"]]} m), '
              f'占据 {int(sub.grid.sum())} 格')
        lay = build_layers(sub, robot, cost)
        print(f'可通行 {int(lay.traversable.sum())} 格, 可站立 {int(lay.standable.sum())} 格')
        occ = np.argwhere(sub.grid > 0)
        trav = np.argwhere(lay.traversable)
        self.msg_occ = MarkerArray()
        self.msg_occ.markers.append(cube_list(occ, sub.origin, sub.res,
                                              (0.85, 0.22, 0.18), 'voxel_occupied', 0, 1.0, 0.98,self.view_frame))
        self.msg_trav = MarkerArray()
        self.msg_trav.markers.append(cube_list(trav, sub.origin, sub.res,
                                               (0.15, 0.75, 0.35), 'voxel_traversable', 0, 0.22, 0.98,self.view_frame))
        self.msg_ground = MarkerArray()
        self.msg_map = None
        if sub.ground_height is not None:
            ij = np.argwhere(np.isfinite(sub.ground_height))
            kk = (sub.ground_height[ij[:,0],ij[:,1]]-sub.origin[2])/sub.res-0.5
            idx = np.c_[ij,kk]
            ground = cube_list(idx,sub.origin,sub.res,(0.1,0.65,0.95),
                               'voxel_ground',0,0.55,0.98,self.view_frame)
            ground.scale.z = 0.02
            self.msg_ground.markers.append(ground)
            from g1_nav3d.terrain import project_terrain
            grid,_ = project_terrain(vm)
            self.msg_map = OccupancyGrid()
            self.msg_map.header.frame_id = self.view_frame
            self.msg_map.info.resolution = vm.res
            self.msg_map.info.width,self.msg_map.info.height = grid.shape[1],grid.shape[0]
            self.msg_map.info.origin.position.x,self.msg_map.info.origin.position.y = map(float,vm.origin[:2])
            self.msg_map.info.origin.orientation.w = 1.0
            data = np.full(grid.shape,-1,np.int8)
            data[grid==254] = 0
            data[grid==0] = 100
            self.msg_map.data = data.ravel().tolist()
        self.publish()
        self.create_timer(5.0, self.publish)
        print('已发 /voxels/occupied(红) 与 /voxels/traversable(绿, 半透明); 每 5 s 重发')

    def publish(self):
        self.pub_occ.publish(self.msg_occ)
        self.pub_trav.publish(self.msg_trav)
        self.pub_ground.publish(self.msg_ground)
        if self.msg_map is not None:
            self.msg_map.header.stamp = self.get_clock().now().to_msg()
            self.pub_map.publish(self.msg_map)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--center', nargs=3, type=float, required=True, metavar=('X', 'Y', 'Z'))
    ap.add_argument('--size', nargs=3, type=float, default=[24, 24, 3], metavar=('DX', 'DY', 'DZ'))
    ap.add_argument('--config',help='与导航相同的机器人参数 YAML')
    a = ap.parse_args()
    rclpy.init()
    node = Voxels(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
