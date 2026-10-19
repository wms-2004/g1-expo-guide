#!/usr/bin/env python3
"""闭环离线仿真: 假机器人 + 我们的规划/控制, 验证能不能真的沿路径走到目标。

假机器人: 按收到的 /nav/cmd_vel_raw 积分运动(一阶速度响应 + 速度/角速度限幅),
把自己的位姿发成 TF map->nav_base, 于是 planner/controller 就在一个闭环里跑。

用法(另开一个终端起 planner/controller 与静态地图):
  ros2 run g1_nav3d nav3d_planner --ros-args -p map_file:=$HOME/maps/course_200m.yaml
  ros2 run g1_nav3d nav3d_controller
  /usr/bin/python3 tools/sim_loop.py --start 2 0 --goal 198 0 --map ~/maps/course_200m.yaml
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Path, Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2
from tf2_ros import TransformBroadcaster

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from g1_nav3d.voxelmap import VoxelMap                              # noqa: E402


class FakeRobot(Node):
    def __init__(self, args, vmap):
        super().__init__('fake_robot')
        self.vmap = vmap
        self.x, self.y = float(args.start[0]), float(args.start[1])
        self.yaw = 0.0
        self.v, self.w = 0.0, 0.0
        self.cmd = Twist()
        self.path = None
        self.traj = [(self.x, self.y)]
        self.v_hist = []
        self.max_v = float(args.max_v)
        self.max_w = float(args.max_w)
        self.v_peak = 0.0
        self.cross_hist = []           # 每步: 到"当时正在跟踪的那条路径"的横向距离
        self.w_hist = []
        self.dt = 0.02
        self.t = 0.0
        self.t0 = time.time()
        self.bc = TransformBroadcaster(self)
        self.create_subscription(Twist, args.cmd_topic, self.on_cmd, 1)
        self.create_subscription(Path, args.plan_topic, self.on_path, 1)
        # "假人": 站在路上挡一会儿, 以机体坐标系发到 /nav/obstacles(控制器的局部避障层用它)
        self.phantom = [float(v) for v in args.phantom.split()] if args.phantom else None
        self.phantom_dist = []
        self.pub_obs = self.create_publisher(PointCloud2, '/nav/obstacles', 1)
        self.pub_odom = self.create_publisher(Odometry, '/nav/odom', 1)
        self.pub_cloud = self.create_publisher(PointCloud2, '/cloud_registered', 1)
        self.create_timer(self.dt, self.step)
        if self.phantom:
            print(f'假人: 位置 ({self.phantom[0]}, {self.phantom[1]}), 半径 {self.phantom[2]} m, '
                  f'出现 {self.phantom[3]}~{self.phantom[4]} s')

    def on_cmd(self, msg):
        self.cmd = msg

    def on_path(self, msg):
        self.path = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                              for p in msg.poses]) if msg.poses else None

    def floor_z(self, x, y):
        """机器人脚下高度 = 该列**最低那段占据的顶面**(=地板), 不是"这一列最高占据"(那可能是货架顶)。
+
        取最高会把机器人放到货架/墙顶上去(实测真厂房把 z 顶到 1.13 m, 规划器按这个 z 裁 ROI
        就把地面那层切掉了 -> 死锁)。
        """
        level = np.asarray(self.vmap.meta.get('level_transform', np.eye(4)),float)
        p = np.array([x,y,0.])@level[:3,:3].T+level[:3,3]
        i = np.clip(self.vmap.world_to_idx(p)[:2], 0, np.asarray(self.vmap.shape[:2]) - 1)
        if self.vmap.ground_height is not None:
            height = float(self.vmap.ground_height[tuple(i)])
            return (height-level[2,0]*x-level[2,1]*y-level[2,3])/level[2,2]
        col = np.nonzero(self.vmap.grid[i[0], i[1]])[0]
        if not len(col):
            return 0.0
        # 从最低的占据层开始往上找连续那一段
        j = 0
        while j + 1 < len(col) and col[j + 1] == col[j] + 1:   # 顺着连续的那一段往上
            j += 1
        height = float(self.vmap.origin[2] + (col[j] + 1) * self.vmap.res)
        return (height-level[2,0]*x-level[2,1]*y-level[2,3])/level[2,2]

    def step(self):
        # 一阶响应: 指令 -> 实际速度(模拟加速限制)
        tau = 0.25
        self.v += (np.clip(self.cmd.linear.x, -self.max_v, self.max_v) - self.v) * self.dt / tau
        self.w += (np.clip(self.cmd.angular.z, -self.max_w, self.max_w) - self.w) * self.dt / tau
        self.x += self.v * math.cos(self.yaw) * self.dt
        self.y += self.v * math.sin(self.yaw) * self.dt
        self.yaw += self.w * self.dt
        self.t += self.dt
        self.v_peak = max(self.v_peak, abs(self.v))
        self.v_hist.append(float(self.cmd.linear.x))
        self.w_hist.append(float(self.w))
        self.cross_hist.append(self.cross_track())
        self.traj.append((self.x, self.y))
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'nav_base'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = self.floor_z(self.x, self.y)+1.3
        t.transform.rotation.z = math.sin(self.yaw / 2)
        t.transform.rotation.w = math.cos(self.yaw / 2)
        self.bc.sendTransform(t)
        odom = Odometry()
        odom.header.stamp = t.header.stamp
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = float(self.v), float(self.w)
        self.pub_odom.publish(odom)
        self.publish_phantom()

    def publish_phantom(self):
        """把假人按**机体坐标系**发成点云(模拟 nav_adapter 的输出)。

        **没有假人的时候也要发一帧空点云** —— 真实的激光雷达/驱动是一直在发的,
        停发会让控制器以为"障碍还在"(实测: 假人 50 s 走后机器人一直停着不动)。
        """
        x0, y0, r, t0, t1 = self.phantom or [0.,0.,0.,1.,0.]
        active = bool(self.phantom) and t0 <= self.t <= t1
        if self.phantom:
            self.phantom_dist.append(np.inf if not active else float(np.hypot(x0-self.x,y0-self.y))-r)
        pts = []
        if active:
            dx, dy = x0 - self.x, y0 - self.y
            c, s = math.cos(-self.yaw), math.sin(-self.yaw)
            fx, fy = c * dx - s * dy, s * dx + c * dy     # 机体坐标系下的位置
            ang = np.linspace(0, 2 * np.pi, 12, endpoint=False)
            # nav_base is at sensor height, not at the floor.
            pts = [(float(fx + r * np.cos(a)), float(fy + r * np.sin(a)), -.8) for a in ang]
            pts += [(float(fx), float(fy), h-1.3) for h in (0.2, 0.8, 1.2)]
        hdr = Header()
        hdr.stamp = self.get_clock().now().to_msg()
        hdr.frame_id = 'nav_base'
        msg = point_cloud2.create_cloud_xyz32(hdr, pts)
        self.pub_obs.publish(msg)
        self.pub_cloud.publish(msg)  # Planner transforms this body-frame cloud itself.

    def cross_track(self):
        """横向偏差 = 机器人到**路径折线**(不是到最近路点)的距离。

        早先按"到最近路点"算, 路点间距 0.5~1.5 m, 于是机器人走在两个路点中间就被
        记成 0.5~1.4 m 的偏差 —— 那是量法错了, 不是跟踪坏了。
        """
        if self.path is None or len(self.path) < 2:
            return float('nan')
        p = self.path[:, :2]
        a, ab = p[:-1], p[1:] - p[:-1]
        r = np.array([self.x, self.y]) - a
        t = np.clip((r * ab).sum(1) / np.maximum((ab ** 2).sum(1), 1e-12), 0.0, 1.0)
        return float(np.linalg.norm(a + t[:, None] * ab - np.array([self.x, self.y]),
                                    axis=1).min())

    def report(self, goal, args):
        traj = np.array(self.traj)
        d = float(np.linalg.norm(traj[-1] - goal))
        v, w = np.array(self.v_hist), np.array(self.w_hist)
        cross = np.array([c for c in self.cross_hist if np.isfinite(c)])
        m = dict(seconds=round(self.t, 1), goal_error=round(d, 3),
                 end=[round(float(self.x), 2), round(float(self.y), 2)],
                 points=int(len(traj)), v_peak=round(self.v_peak, 2),
                 v_mean=round(float(v.mean()), 3) if len(v) else None,
                 v_zero_ratio=round(float((v < 1e-6).mean()), 3) if len(v) else None,
                 v_p50=round(float(np.percentile(v, 50)), 2) if len(v) else None,
                 v_p90=round(float(np.percentile(v, 90)), 2) if len(v) else None,
                 cross_mean=round(float(cross.mean()), 3) if len(cross) else None,
                 cross_p95=round(float(np.percentile(cross, 95)), 3) if len(cross) else None,
                 cross_max=round(float(cross.max()), 3) if len(cross) else None,
                 w_p95=round(float(np.percentile(np.abs(w), 95)), 3) if len(w) else None,
                 w_sign_flips=int(np.sum(np.diff(np.sign(w)) != 0)) if len(w) else 0)
        gates = {
            '到点误差 ≤ %.2f m' % args.max_goal_error: d <= args.max_goal_error,
            '平均横向误差 ≤ %.2f m' % args.max_cross_mean:
                len(cross) and cross.mean() <= args.max_cross_mean,
            '横向误差 p95 ≤ %.2f m' % args.max_cross_p95:
                len(cross) and np.percentile(cross, 95) <= args.max_cross_p95,
            '零速占比 ≤ %.0f%%' % (100 * args.max_zero_ratio):
                len(v) and (v < 1e-6).mean() <= args.max_zero_ratio,
        }
        m['gates'] = {k: bool(x) for k, x in gates.items()}
        if self.phantom:
            pd = np.array(self.phantom_dist, float)
            pd = pd[np.isfinite(pd)]
            t0, t1 = self.phantom[3], self.phantom[4]
            n0, n1 = int(t0 / self.dt), int(t1 / self.dt)
            vwin = v[n0:n1] if len(v) > n1 else v[n0:]
            # 零速门限只看"假人窗口之外"(窗口内停下来等人是**要的行为**, 不该算它不合格)
            pad = int(3.0 / self.dt)
            vout = np.concatenate([v[:max(0, n0 - pad)], v[min(len(v), n1 + pad):]])
            m['phantom_min_clearance'] = round(float(pd.min()), 3) if len(pd) else None
            m['phantom_zero_cmd_ratio'] = round(float((vwin < 1e-6).mean()), 3) if len(vwin) else None
            gates['假人期间没撞上去(最近处 ≥ 半径)'] = bool(len(pd) and pd.min() >= -0.05)
            gates['绕行或等待时保持机体余量 ≥0.35m'] = bool(len(pd) and pd.min() >= .35)
            gates['假人走开后恢复行驶(零速 ≤20%)'] = bool(len(vout) and (vout < 1e-6).mean() <= 0.2)
            m['gates'] = {k: bool(x) for k, x in gates.items()}
            m['pass'] = all(m['gates'].values())
        m['pass'] = all(m['gates'].values())
        print(f'仿真结束: 用时 {self.t:.1f} s, 终点 ({self.x:.2f},{self.y:.2f}), 离目标 {d:.2f} m, '
              f'轨迹点 {len(traj)}, 峰值速度 {self.v_peak:.2f} m/s')
        if len(v):
            print(f'  指令 vx: 均值 {v.mean():.3f}, 零指令占比 {100*(v < 1e-6).mean():.0f}%, '
                  f'分位 50/90 = {np.percentile(v,50):.2f}/{np.percentile(v,90):.2f} m/s')
        if len(cross):
            print(f'  跟踪横向偏差(对当时正在跟踪的路径) 均值 {cross.mean():.2f} / '
                  f'p95 {np.percentile(cross,95):.2f} / 最大 {cross.max():.2f} m')
            print(f'  角速度 |w| p95 {np.percentile(np.abs(w),95):.2f} rad/s, '
                  f'换向 {int(np.sum(np.diff(np.sign(w)) != 0))} 次(抖动指标)')
        for k, okk in m['gates'].items():
            print(f'  [{"✓" if okk else "✗"}] {k}')
        print(f"  跟踪质量: {'全部达标 ✓' if m['pass'] else '有不达标项 ✗'}")
        out = os.path.expanduser(args.out)
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        n = len(traj)                                  # traj 比逐步序列多一个初始点
        vv = np.pad(np.asarray(self.v_hist), (1, 0))[:n]
        ww = np.pad(np.asarray(self.w_hist), (1, 0))[:n]
        cc = np.pad(np.asarray(self.cross_hist), (1, 0), constant_values=np.nan)[:n]
        np.savetxt(out + '_traj.csv',
                   np.column_stack([np.linspace(0, self.t, n), traj, vv, ww, cc]),
                   delimiter=',', header='t,x,y,cmd_v,w,cross', comments='')
        json.dump(m, open(out + '_report.json', 'w'), ensure_ascii=False, indent=2)
        print(f'  明细: {out}_traj.csv / {out}_report.json')
        return m


def main():
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    if not (domain.isdigit() and 1 <= int(domain) <= 232 and os.environ.get('ROS_LOCALHOST_ONLY') == '1'):
        raise RuntimeError('仿真须使用独立 ROS_DOMAIN_ID 和 ROS_LOCALHOST_ONLY=1')
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=os.path.expanduser('~/maps/course_200m.yaml'))
    ap.add_argument('--start', nargs=2, type=float, default=[2.0, 0.0])
    ap.add_argument('--goal', nargs=2, type=float, default=[198.0, 0.0])
    ap.add_argument('--max-v', type=float, default=0.3)
    ap.add_argument('--max-w', type=float, default=0.6)
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--cmd-topic', default='/nav/cmd_vel_raw')
    ap.add_argument('--plan-topic', default='/nav3d/plan')
    ap.add_argument('--phantom', default='',
                    help='"X Y R T0 T1": 在 (X,Y) 放一个半径 R 的假人, T0~T1 秒之间挡在路上')
    ap.add_argument('--out', default='~/桌面/导航/g1_nav3d_demo/course/sim')
    ap.add_argument('--max-goal-error', type=float, default=0.35)
    ap.add_argument('--max-cross-mean', type=float, default=0.25)
    ap.add_argument('--max-cross-p95', type=float, default=0.45)
    ap.add_argument('--max-zero-ratio', type=float, default=0.10)
    a = ap.parse_args()
    vmap = VoxelMap.load(a.map)
    rclpy.init()
    node = FakeRobot(a, vmap)
    from geometry_msgs.msg import PoseStamped
    pub = node.create_publisher(PoseStamped, '/goal_pose', 1)
    goal = np.array(a.goal, float)
    sent = False
    t0 = time.time()
    while rclpy.ok() and time.time() - t0 < a.timeout:
        rclpy.spin_once(node, timeout_sec=0.02)
        if not sent and time.time() - t0 > 2.0:
            m = PoseStamped()
            m.header.frame_id = 'map'
            m.header.stamp = node.get_clock().now().to_msg()
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(goal[0]), float(goal[1]), 0.1
            m.pose.orientation.w = 1.0
            pub.publish(m)
            sent = True
            print('已发目标', goal)
        if sent and np.linalg.norm([node.x - goal[0], node.y - goal[1]]) < 0.35:
            print('到达目标 ✓')
            break
    m = node.report(goal, a)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if m['pass'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
