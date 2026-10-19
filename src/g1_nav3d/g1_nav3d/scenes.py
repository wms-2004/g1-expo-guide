"""合成测试场景: 地板 + 墙 + 台阶/矮障碍/悬空天花板, 用来验证 3D 规划的越障语义。"""
from __future__ import annotations

import numpy as np

from .voxelmap import VoxelMap, OCC


class Scene:
    def __init__(self, size_xy=(10.0, 8.0), res=0.1, floor_z=0.0, height=3.0,
                 floor_thickness=0.3, z_margin=0.5):
        self.res = float(res)
        self.size = (float(size_xy[0]), float(size_xy[1]))
        self.floor_z = float(floor_z)
        self.height = float(height)
        self.origin = np.array([0.0, 0.0, floor_z - z_margin - floor_thickness])
        shape = (int(round(size_xy[0] / res)), int(round(size_xy[1] / res)),
                 int(round((height + z_margin + floor_thickness) / res)))
        self.grid = np.zeros(shape, np.uint8)
        self.k_floor = int(round((floor_z - self.origin[2]) / res))       # 地板顶面对应的 z 索引
        self.k_bot = max(0, self.k_floor - int(round(floor_thickness / res)))
        self.grid[:, :, self.k_bot:self.k_floor] = OCC                     # 地板
        self.res = float(res)

    def _idx(self, v):
        return int(round((v - self.origin[2]) / self.res))

    def box(self, x0, x1, y0, y1, height, z0=None, thick=None):
        """放一个从 z0(默认地板面) 起、高 height 的实心块。"""
        z0 = self.floor_z if z0 is None else z0
        k0, k1 = self._idx(z0), self._idx(z0 + height)
        self.grid[int(round(x0 / self.res)):int(round(x1 / self.res)),
                  int(round(y0 / self.res)):int(round(y1 / self.res)), k0:k1] = 0   # 清出空间
        self.grid[int(round(x0 / self.res)):int(round(x1 / self.res)),
                  int(round(y0 / self.res)):int(round(y1 / self.res)), k0:k1] = OCC
        return self

    def overhead(self, x0, x1, y0, y1, z, thick=0.3):
        """悬空天花板(天花板的底面在 z)。"""
        k0, k1 = self._idx(z), self._idx(z + thick)
        self.grid[int(round(x0 / self.res)):int(round(x1 / self.res)),
                  int(round(y0 / self.res)):int(round(y1 / self.res)), k0:k1] = OCC
        return self

    def corridor(self, y0, y1, wall_height=2.0, thick=0.2):
        """把走廊两侧堵上墙, 前后留通。"""
        self.box(0.0, self.size[0], y0 - thick, y0, wall_height, z0=self.floor_z)
        self.box(0.0, self.size[0], y1, y1 + thick, wall_height, z0=self.floor_z)
        return self

    def ramp(self, x0, x1, y0, y1, rise, z0=None):
        """从 x0 处地面升到 x1 处 rise 高的坡道(实心楔形, 能走上去)。"""
        z0 = self.floor_z if z0 is None else z0
        i0, i1 = int(round(x0 / self.res)), int(round(x1 / self.res))
        j0, j1 = int(round(y0 / self.res)), int(round(y1 / self.res))
        kb = max(0, self._idx(z0 - 0.3))
        for i in range(i0, i1):
            h = z0 + rise * (i - i0) / max(1, i1 - i0)
            self.grid[i, j0:j1, kb:self._idx(h) + 1] = OCC
        return self

    def stairs(self, x0, y0, y1, n_steps, rise, run, width=None):
        """沿 +x 方向的楼梯: n_steps 级, 每级升 rise、进深 run。"""
        width = run if width is None else width
        for k in range(n_steps):
            a = x0 + k * run
            self.box(a, a + width, y0, y1, (k + 1) * rise, z0=self.floor_z)
        return self

    def pit(self, x0, x1, y0, y1, depth):
        """把一块地面挖下去 depth(需要能下/能上才算能过)。"""
        i0, i1 = int(round(x0 / self.res)), int(round(x1 / self.res))
        j0, j1 = int(round(y0 / self.res)), int(round(y1 / self.res))
        kb, kf = self.k_bot, self.k_floor
        self.grid[i0:i1, j0:j1, kb:kf] = 0                       # 挖掉原地面
        d = max(1, int(round(depth / self.res)))
        self.grid[i0:i1, j0:j1, max(0, kb - d):kf - d] = OCC     # 坑底铺地板
        self.grid[i0:i1, j0:j1, kf - d:kf + 1] = 0               # 坑内清空
        return self

    def slope(self, gx=0.0, gy=0.0):
        """把地面整体倾斜: z 抬高 gx*x + gy*y(横向坡 = gy≠0)。"""
        i, j = np.meshgrid(np.arange(self.grid.shape[0]), np.arange(self.grid.shape[1]), indexing='ij')
        x = i * self.res
        y = j * self.res
        lift = np.rint((gx * x + gy * y) / self.res).astype(int)
        base = np.zeros(self.grid.shape[:2], int)
        for k in range(self.k_floor, self.grid.shape[2]):
            base[self.grid[:, :, k] > 0] = k + lift[self.grid[:, :, k] > 0]
        new = np.zeros_like(self.grid)
        for k in range(self.k_bot, self.k_floor):                # 地板整体抬
            sel = self.grid[:, :, k] > 0
            kk = np.clip(k + lift, 0, self.grid.shape[2] - 1)
            new[sel, kk[sel]] = OCC
        new[new > 1] = OCC
        for k in range(self.k_floor, self.grid.shape[2]):        # 上面的结构跟着抬
            sel = self.grid[:, :, k] > 0
            kk = np.clip(k + lift, 0, self.grid.shape[2] - 1)
            new[sel, kk[sel]] = OCC
        self.grid = new
        return self

    def cross_wall(self, x, y0, y1, height, thick=0.2, gap=None, gap_y=None):
        """横跨走廊的墙, 可选留一道 gap 宽的缝。"""
        if gap is None:
            self.box(x, x + thick, y0, y1, height, z0=self.floor_z)
        else:
            gy = gap_y if gap_y is not None else (y0 + y1) / 2
            self.box(x, x + thick, y0, gy - gap / 2, height, z0=self.floor_z)
            self.box(x, x + thick, gy + gap / 2, y1, height, z0=self.floor_z)
        return self

    def voxelmap(self, frame_id='map'):
        return VoxelMap(self.grid.copy(), self.res, self.origin, frame_id)


def flat_room(size=(10.0, 8.0), res=0.1):
    s = Scene(size, res)
    s.corridor(-0.1, size[1] + 0.1, wall_height=2.5)
    return s.voxelmap()


def corridor_with_obstacle(obstacle_height, size=(12.0, 3.0), res=0.1):
    """一条走廊, 中间一道横跨的障碍: 矮的能跨过去, 高的过不去。"""
    s = Scene(size, res)
    s.corridor(0.0, size[1], wall_height=2.5)
    s.box(size[0] / 2 - 0.2, size[0] / 2 + 0.2, 0.0, size[1], obstacle_height)
    return s.voxelmap()


def corridor_with_overhang(clearance, size=(12.0, 3.0), res=0.1):
    """走廊中段有个悬空天花板, 离地只有 clearance 米。"""
    s = Scene(size, res)
    s.corridor(0.0, size[1], wall_height=3.0)
    s.overhead(size[0] / 2 - 1.0, size[0] / 2 + 1.0, 0.0, size[1], clearance)
    return s.voxelmap()


def corridor_with_gap(gap_width, size=(12.0, 3.0), res=0.1):
    """走廊中间只剩 gap_width 宽的缝(两侧被堵)。"""
    half = gap_width / 2.0
    cy = size[1] / 2
    s = Scene(size, res)
    s.corridor(0.0, size[1], wall_height=2.5)
    s.box(size[0] / 2 - 0.2, size[0] / 2 + 0.2, 0.0, cy - half, 2.0)
    s.box(size[0] / 2 - 0.2, size[0] / 2 + 0.2, cy + half, size[1], 2.0)
    return s.voxelmap()


# ---------------------------------------------------------------------------
# 带真值的复杂地形测试集: 每个场景给出地图 + 起终点 + "应该怎么走"的判据
# ---------------------------------------------------------------------------

def _spec(name, desc, build, start, goal, expect):
    return dict(name=name, desc=desc, build=build, start=start, goal=goal, expect=expect)


def scene_specs():
    """返回测试场景列表。expect 里的字段就是断言用的真值。"""
    def flat():
        s = Scene((12.0, 6.0)); s.corridor(0.0, 6.0); return s.voxelmap()

    def step(h):
        s = Scene((12.0, 3.0)); s.corridor(0.0, 3.0)
        s.cross_wall(6.0, 0.0, 3.0, h)
        return s.voxelmap()

    def stairs(n, rise):
        s = Scene((12.0, 3.0)); s.corridor(0.0, 3.0)
        s.stairs(5.0, 0.0, 3.0, n, rise, 0.4)
        s.box(5.0 + n * 0.4, 12.0, 0.0, 3.0, n * rise, z0=0.0)   # 楼梯顶上的平台
        return s.voxelmap()

    def ramp():
        s = Scene((12.0, 3.0)); s.corridor(0.0, 3.0)
        s.ramp(5.0, 8.0, 0.0, 3.0, 0.6)
        s.box(8.0, 12.0, 0.0, 3.0, 0.6, z0=0.0)
        return s.voxelmap()

    def pit(depth):
        s = Scene((12.0, 3.0)); s.corridor(0.0, 3.0)
        s.pit(5.5, 6.5, 0.0, 3.0, depth)
        return s.voxelmap()

    def gap(w):
        s = Scene((12.0, 3.0)); s.corridor(0.0, 3.0)
        s.cross_wall(6.0, 0.0, 3.0, 2.0, gap=w)
        return s.voxelmap()

    def ceiling(h):
        s = Scene((12.0, 3.0)); s.corridor(0.0, 3.0, wall_height=3.0)
        s.overhead(5.0, 7.0, 0.0, 3.0, h)
        return s.voxelmap()

    def slalom():
        s = Scene((12.0, 6.0)); s.corridor(0.0, 6.0)
        s.cross_wall(3.5, 0.0, 4.6, 2.0)          # 从下方绕
        s.cross_wall(7.0, 1.4, 6.0, 2.0)          # 从上方绕
        return s.voxelmap()

    def two_levels():
        s = Scene((12.0, 4.0), height=4.0); s.corridor(0.0, 4.0, wall_height=3.5)
        s.box(6.0, 12.0, 0.0, 4.0, 0.8, z0=0.0)   # 右半是 0.8 m 高台(直面爬不上去)
        s.stairs(4.8, 0.2, 1.4, 4, 0.2, 0.3)      # 只有靠 y=0.2~1.4 一侧的楼梯能上去
        return s.voxelmap()

    def mezzanine():
        """真·两层: 一层地面能走, 上面 1.6 m 处还有一层走廊(顶面 1.9 m), 只有坡道能上去。

        这是对"多层/上下层"的关键回归: 上层的占据体素不能把下层路面判死, 下层的
        preblocked(悬空/贴墙启发式)也不能顺着柱子往上把二层地面判死 —— 两条都靠
        build_layers 里 "遇到下一层占据就复位" 的规则保证。"""
        s = Scene((16.0, 6.0), height=4.6)
        s.corridor(-0.1, 6.1, wall_height=3.6)
        s.overhead(7.5, 14.0, 0.0, 6.0, z=1.6, thick=0.3)   # 二层走廊: 底面 1.6, 顶面 1.9
        s.ramp(1.0, 7.5, 2.5, 4.5, rise=1.9)                # 只有这条坡道能上二层
        return s.voxelmap()

    S = []
    S.append(_spec('01_flat', '平地走廊: 直着走, 高度不变',
                   flat, (1.0, 3.0, 0.05), (11.0, 3.0, 0.05),
                   dict(pass_=True, max_z=0.20, straight_max=1.15, min_clear=0.30)))
    S.append(_spec('02_step_10cm', '10 cm 坎: G1 应该踩过去',
                   lambda: step(0.10), (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=True, min_z_top=0.10, straight_max=1.25)))
    S.append(_spec('03_step_60cm', '60 cm 墙: G1 上不去, 必须无解',
                   lambda: step(0.60), (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=False)))
    S.append(_spec('04_stairs_15cm', '4 级 15 cm 楼梯: 应该一级一级上去',
                   lambda: stairs(4, 0.15), (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=True, min_z_top=0.55, straight_max=1.35)))
    S.append(_spec('05_stairs_30cm', '3 级 30 cm 楼梯: 超步高, 应该无解',
                   lambda: stairs(3, 0.30), (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=False)))
    S.append(_spec('06_ramp_60cm', '0.6 m 坡道: 应该走上去(不是台阶)',
                   ramp, (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=True, min_z_top=0.55, straight_max=1.35)))
    S.append(_spec('07_pit_10cm', '10 cm 浅坑: 能下能上, 应该过去',
                   lambda: pit(0.10), (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=True, max_z=0.25)))
    S.append(_spec('08_pit_40cm', '40 cm 深坑: 下去了上不来, 应该无解',
                   lambda: pit(0.40), (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=False)))
    S.append(_spec('09_gap_70cm', '0.7 m 窄缝: G1 机体 0.74 m 挤不过, 应该无解',
                   lambda: gap(0.70), (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=False)))
    S.append(_spec('10_ceiling_1m', '1.0 m 矮天花板: G1 高 1.35 m 钻不过, 应该无解',
                   lambda: ceiling(1.00), (1.0, 1.5, 0.05), (11.0, 1.5, 0.05),
                   dict(pass_=False)))
    S.append(_spec('11_slalom', '两道错位墙: 必须有明显绕行(直线比要大)',
                   slalom, (1.0, 1.5, 0.05), (11.0, 4.5, 0.05),
                   dict(pass_=True, straight_min=1.25, min_clear=0.20)))
    S.append(_spec('12_two_levels', '0.8 m 高台: 只能走侧边楼梯上去',
                   two_levels, (1.5, 3.0, 0.05), (10.0, 3.0, 0.85),
                   dict(pass_=True, min_z_top=0.75, straight_min=1.15,
                        # 高处台阶(落差已超过下台阶能力)上必须走中间; 最低一级允许从侧面踏上
                        xy_keep=[((4.75, 6.05), (0.42, 1.18)),
                                 ((6.05, 12.0), (0.22, 3.78))])))    # 平台上不许贴边
    S.append(_spec('13_mezzanine_upper', '两层: 一层能钻二层楼下的空当, 上二层只能走坡道',
                   mezzanine, (2.0, 3.5, 0.05), (12.5, 3.0, 1.95),
                   dict(pass_=True, min_z_top=1.85, straight_min=1.02,
                        z_keep=[((8.5, 14.0), 1.85)])))
    S.append(_spec('14_mezzanine_lower', '两层: 二层楼道不能把下面一层堵死',
                   mezzanine, (2.0, 1.0, 0.05), (12.5, 1.0, 0.05),
                   dict(pass_=True, max_z=0.25, straight_max=1.10)))
    return S
