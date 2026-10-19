"""三维体素路径规划。

结构参考机器人工匠阿杰的 jie_3d_nav / octo_planner:
    occupied(占据)  ->  preblocked(贴高墙/悬空/边沿的禁行启发式)  ->  traversable(可站立)
    -> 26 邻域 A* + preblocked 风险代价带

为宇树 G1 人型机器人做的改动(阿杰那套是给机器狗的):
  1. 机体体积检查用**圆柱**(footprint_radius × body_height), 阿杰用半径 0.2 的球;
     人型个子高, 必须检查头顶/身体高度的净空, 也要能钻不过去的矮空间直接禁行。
  2. 显式给出**抬腿/落腿高度** max_step_up / max_step_down, 决定 A* 允许的层间跳变,
     并同步放宽 preblocked 的"贴墙判据"(阿杰固定按 1 个体素判, 狗腿短)。
  3. 台阶代价与风险代价可配, 因为人型越障靠步态, 越高的坎越慢越危险。
  4. 支持外部禁行层(手工标注/动态障碍), 与阿杰的 external_preblocked 一致。
"""
from __future__ import annotations

from dataclasses import dataclass, field
import numpy as np
from scipy import ndimage
from scipy import sparse
from scipy.sparse.csgraph import dijkstra


@dataclass
class RobotModel:
    footprint_radius: float = 0.35      # 躯干水平半径(没给 body_segments 时的兜底)
    body_height: float = 1.35           # 从落脚面算起需要净空的高度(G1 身高约 1.32m)
    safety_margin: float = 0.05         # 额外水平安全边
    step_up: float = 0.15               # 能上的最大台阶高度
    step_down: float = 0.20             # 能下的最大落差
    step_height_limit: float = 0.0      # >0: 真实高度差严格小于该值; 0 保留旧量化规则
    support_xy_radius: float = 0.10     # 地面支撑允许的水平容差(补点云缝隙)
    support_depth: float = 0.20         # 地面支撑允许的垂直容差
    # 人型机体分段圆柱 ((z 下沿, z 上沿, 半径), ...), z 从落脚面算起。
    # 默认: 小腿/脚(抬脚高度以上)细, 躯干/手臂粗, 头肩收窄。矮障碍落在 foot_clearance
    # 以下就不挡靠近 —— 这正是"迈步越障"和机器狗"球体积"的差别。
    body_segments: tuple = ()
    foot_clearance: float = 0.10        # 脚能直接迈过去的高度
    step_reach: float = 0.50            # 迈步够得着的水平距离(人型抬腿迈步, 实机标定)
    edge_margin: float = 0.18           # 落脚点周围这个半径内不能有落差(平台边缘/坑沿/悬空)

    def segments(self):
        if self.body_segments:
            return tuple(self.body_segments)
        return ((self.foot_clearance, self.body_height, self.footprint_radius),)


@dataclass
class CostModel:
    slope_cost: float = 2.0             # 每米升降的额外代价系数
    risk_weight: float = 1.5            # 风险带权重(同阿杰 preblocked_costmap_weight)
    risk_radius: float = 0.30           # 风险带半径
    edge_weight: float = 1.0            # "离落差越近越贵"的权重: 让人型走中间而不是贴沿
    edge_band: float = 0.80             # 边缘代价的作用带宽 m
    edge_drop_ref: float = 0.30         # 落差到这个量级就算满代价(配合 foot_clearance 用)
    clear_weight: float = 1.5           # 净空代价权重: 离不可通行区(墙/落差)越近代价越高
    clear_band: float = 0.80            # 净空代价作用带宽 m
    turn_cost: float = 0.0              # 预留: 转向代价
    prefer_low: bool = True             # 同一列有多个可站立面时偏好最低的


@dataclass
class Layers:
    """一层楼/一个 ROI 的派生栅格, 全是布尔数组(shape = vmap.shape)。"""
    occupied: np.ndarray
    standable: np.ndarray
    preblocked: np.ndarray
    traversable: np.ndarray
    risk: np.ndarray
    origin: np.ndarray = field(default_factory=lambda: np.zeros(3))
    res: float = 0.1


def _disk(r):
    k = int(r)
    yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
    return (xx * xx + yy * yy) <= r * r


def _dilate_xy(mask, r_cells):
    """水平膨胀。用 OpenCV 逐层做: scipy 的 maximum_filter 在百万级体素上慢十倍以上。"""
    import cv2
    if r_cells < 1:
        return mask.copy()
    k = int(r_cells)
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
    out = np.empty_like(mask)
    for z in range(mask.shape[2]):
        out[:, :, z] = cv2.dilate(mask[:, :, z].astype(np.uint8), ker).astype(bool)
    return out


def _erode_xy(mask, r_cells):
    """水平方向腐蚀: 半径内必须全部为真(用来做"边缘安全距离")。图外算假。"""
    import cv2
    if r_cells < 1:
        return mask.copy()
    k = int(r_cells)
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
    out = np.empty_like(mask)
    for z in range(mask.shape[2]):
        out[:, :, z] = cv2.erode(mask[:, :, z].astype(np.uint8), ker).astype(bool)
    return out


def _edt_xy(mask):
    """逐层 2D 距离变换(到最近 False 的距离, 单位: 像素)。cv2 比 scipy 快很多。"""
    import cv2
    out = np.empty(mask.shape, np.float32)
    for z in range(mask.shape[2]):
        out[:, :, z] = cv2.distanceTransform(mask[:, :, z].astype(np.uint8), cv2.DIST_L2, 5)
    return out


def _shift_up(mask, dz):
    """out[..., z] = mask[..., z - dz]"""
    out = np.zeros_like(mask)
    out[..., dz:] = mask[..., :-dz]
    return out


def _shift_dn(mask, dz):
    """out[..., z] = mask[..., z + dz]"""
    out = np.zeros_like(mask)
    out[..., :-dz] = mask[..., dz:]
    return out


def crop(vmap, lo, hi, margin_cells=1, return_slices=False):
    """按世界坐标裁剪出子图(规划前先裁小, 大图才跑得动)。"""
    from .voxelmap import VoxelMap
    i0 = np.maximum(np.floor((np.asarray(lo) - vmap.origin) / vmap.res).astype(int) - margin_cells, 0)
    i1 = np.minimum(np.ceil((np.asarray(hi) - vmap.origin) / vmap.res).astype(int) + margin_cells,
                    np.asarray(vmap.shape))
    if np.any(i1 <= i0):
        raise ValueError('裁剪范围为空')
    sl = (slice(i0[0], i1[0]), slice(i0[1], i1[1]), slice(i0[2], i1[2]))
    sub = vmap.grid[sl]
    ground = None if vmap.ground_height is None else vmap.ground_height[sl[:2]]
    out = VoxelMap(sub, vmap.res, vmap.origin + i0 * vmap.res, vmap.frame_id, vmap.meta, ground)
    return (out, sl) if return_slices else out


def build_layers(vmap, robot: RobotModel, cost: CostModel | None = None,
                 outside_is_occupied=True, extra_preblocked=None, extra_free=None) -> Layers:
    """占据 -> 地面支撑 -> 可站立 -> 禁行 -> 风险, 全部向量化。

    extra_preblocked / extra_free 是外部注入的两层(同一 shape 或未 pad 的 shape):
    前者把格子判成禁行(人工划禁行区/动态障碍), 后者把格子从"占据"里**抠掉**
    (人工清除点云噪声/幻影障碍), 两者都不改静态地图文件本身。
    """
    cost = cost or CostModel()
    res = vmap.res
    occ = vmap.grid.astype(bool)
    if extra_free is not None:                  # 先抠空, 再判支撑/净空
        ef = extra_free
        if ef.shape != occ.shape:
            ef = np.pad(ef, ((1, 1), (1, 1), (0, 0)), constant_values=False)
        occ = occ & ~ef
    if outside_is_occupied:                     # 图外的未观测空间当障碍, 避免贴边/走出图
        occ = np.pad(occ, ((1, 1), (1, 1), (0, 0)), constant_values=True)

    # 1) 地面支撑: 往下 support_depth 内、水平 support_xy_radius 内有占据
    sup_xy = _dilate_xy(occ, int(round(robot.support_xy_radius / res)))
    depth = max(1, int(round(robot.support_depth / res)))
    support = np.zeros_like(sup_xy)
    for dz in range(1, depth + 1):
        support |= _shift_up(sup_xy, dz)

    verified_surface = None
    if vmap.ground_height is not None:
        ground = vmap.ground_height
        if outside_is_occupied:
            ground = np.pad(ground,((1,1),(1,1)),constant_values=np.nan)
        zz = vmap.origin[2]+(np.arange(occ.shape[2])+0.5)*res
        above_ground = zz[None,None,:]-ground[:,:,None]
        # Identified support must be on this surface, not on a table or wall top.
        # The foot voxel center stays above the measured surface. A center
        # exactly on a .15m tread must not collide with the next tread's floor.
        verified_surface = np.isfinite(ground)[:,:,None] & (above_ground>=res*.5-1e-6) & \
                           (above_ground<res*1.5-1e-6)
        # One consistent foot surface per column. Sparse original floor returns
        # must not alternate the route between +.05m and +.15m voxel centers.
        support = verified_surface

    nz = occ.shape[2]
    blocked = np.zeros_like(occ)
    for z0, z1, rad in robot.segments():      # 分段圆柱: 小腿细、躯干粗, 各查各的层
        # Collision samples are voxel centers relative to the foot center.
        # Rounding a .35m torso bottom down to .30m falsely hits the second
        # .15m stair tread even though it is below the torso's physical band.
        k0 = max(0, int(np.ceil(z0 / res-1e-6)))
        k1 = max(k0 + 1, int(np.ceil(z1 / res)))
        cyl = _dilate_xy(occ, int(np.ceil((rad + robot.safety_margin) / res)))
        cs = np.cumsum(cyl, axis=2, dtype=np.int32)
        cs = np.concatenate([np.zeros(cs.shape[:2] + (1,), np.int32), cs], axis=2)
        zi = np.arange(nz)
        blocked |= (cs[:, :, np.minimum(zi + k1 + 1, nz)] -
                    cs[:, :, np.minimum(zi + k0, nz)]) > 0

    # 边缘/悬崖: 落脚点水平 edge_margin 内不能有"超过下台阶能力"的落差(更高的台阶/墙不算,
    # 身后低一级的踏步也不算, 只有真的踩空/掉下去才算), 否则人会贴着平台边/楼梯沿走。
    down_cells = max(1, int(np.round(robot.step_down / res)))
    sup_at_or_above = np.cumsum(support[:, :, ::-1], axis=2)[:, :, ::-1] > 0
    ok_ground = np.empty_like(sup_at_or_above)
    ok_ground[:, :, :down_cells] = sup_at_or_above[:, :, :1]      # 底部几层用最底层作参考
    ok_ground[:, :, down_cells:] = sup_at_or_above[:, :, :-down_cells]
    edge_cells = int(np.ceil(robot.edge_margin / res))
    safe_side = _erode_xy(ok_ground, edge_cells) if edge_cells > 0 else ok_ground
    free_foot = (~occ) if verified_surface is None else ((~occ)|verified_surface)
    standable = free_foot & support & (~blocked) & safe_side

    # 3) preblocked: 阿杰那两条启发式(贴高墙 / 悬空), 抬腿高度写进"高墙"判据
    # 步高量化到体素: 台阶能力 ±res/2 的误差, 由 res 决定(实测标定时一起看)
    up_cells = max(1, int(np.round(robot.step_up / res)))
    dil = ndimage.maximum_filter(occ, size=(3, 3, 1), mode='nearest')
    ero = ndimage.minimum_filter(occ, size=(3, 3, 1), mode='nearest', cval=1)
    below = np.zeros_like(occ)
    below[..., 1:] = occ[..., :-1]
    above = np.zeros_like(occ)
    above[..., :-1] = occ[..., 1:]
    wall_above = np.zeros_like(occ)
    for dz in range(1, up_cells + 1):           # 邻居柱子里上方 up_cells 之内有占据 = 挡路的墙
        wall_above |= _shift_dn(dil, dz)
    preblocked = (~occ) & ((below & wall_above) | (~ero & ~above & ~below))
    if verified_surface is not None:
        preblocked &= ~verified_surface

    # 4) 列下方的 preblocked 会否决可站立(与阿杰 isCellTraversable 里的向下扫描等价)
    bad_below = np.zeros_like(occ)
    state = np.zeros(occ.shape[:2], bool)
    for z in range(1, nz):
        state = np.where(occ[..., z - 1], False, state | preblocked[..., z - 1])
        bad_below[..., z] = state

    traversable = standable & ~preblocked & (~bad_below if verified_surface is None else
                                           (~bad_below)|verified_surface)
    if extra_preblocked is not None:
        extra = extra_preblocked
        if extra.shape != occ.shape:            # 允许传未 pad 的形状
            extra = np.pad(extra, ((1, 1), (1, 1), (0, 0)), constant_values=False)
        traversable &= ~extra
        preblocked |= extra

    # 5) 风险代价带(离禁行格越近代价越高), 阿杰的 preblocked_costmap
    risk = np.zeros(occ.shape, np.float32)
    if cost.risk_radius > 0:
        d = ndimage.distance_transform_edt(~preblocked)
        rad = cost.risk_radius / res + 1.0
        risk = cost.risk_weight * np.clip(1.0 - d / rad, 0.0, 1.0).astype(np.float32)
        risk[preblocked] = cost.risk_weight
    if cost.edge_weight > 0:
        # 落差代价: 用"局部地面高度"算 附近地面比脚底低多少, 落差越大越贵。
        # 这样窄结构(楼梯/窄台)上会出现"越靠边越贵"的梯度, 路径才会往中间走;
        # 只看"是否超过下台阶能力"的硬判据在 1.2 m 宽的楼梯上完全没有梯度。
        zz = np.arange(occ.shape[2])[None, None, :]
        ground = np.maximum.accumulate(np.where(occ, zz, -1), axis=2)     # 该层及以下最高占据
        r = max(1, int(np.round(robot.edge_margin / res)))
        drop_ref = max(0.05, cost.edge_drop_ref)
        import cv2
        ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        gmin_all = np.empty(ground.shape, np.float32)
        for z in range(occ.shape[2]):
            # 最小值滤波 = 形态学腐蚀(带常数边界 -1: 图外当作"没有地面")
            gmin_all[:, :, z] = cv2.erode(ground[:, :, z].astype(np.float32) + 1, ker,
                                          borderType=cv2.BORDER_CONSTANT, borderValue=0) - 1
        for z in range(occ.shape[2]):
            drop = (z - gmin_all[:, :, z]) * res
            risk[:, :, z] += cost.edge_weight * np.clip(
                (drop - robot.foot_clearance) / drop_ref, 0.0, 1.0).astype(np.float32)
    if cost.clear_weight > 0:
        # 净空代价: 离"不可通行"越近越贵 -> 走廊/楼梯/门洞里自然走中间
        band = max(res, cost.clear_band)
        d_all = _edt_xy(traversable) * res
        for z in range(occ.shape[2]):
            risk[:, :, z] += cost.clear_weight * (
                1.0 - np.clip(d_all[:, :, z] / band, 0.0, 1.0)).astype(np.float32) ** 2

    sl = (slice(1, -1), slice(1, -1), slice(None)) if outside_is_occupied else \
         (slice(None), slice(None), slice(None))
    return Layers(occupied=occ[sl].copy(), standable=standable[sl], preblocked=preblocked[sl],
                  traversable=traversable[sl], risk=risk[sl], origin=vmap.origin, res=res)


def _neighbor_offsets(res, robot: RobotModel):
    up = max(1, int(np.round(robot.step_up / res)))
    down = max(1, int(np.round(robot.step_down / res)))
    reach = max(1, int(np.round(robot.step_reach / res)))
    offs, seen = [], set()

    def add(dx, dy, dz):
        if (dx, dy, dz) in seen or (dx == dy == dz == 0):
            return
        seen.add((dx, dy, dz))
        offs.append((dx, dy, dz, float(np.sqrt(dx * dx + dy * dy + dz * dz)) * res))

    # 平地(dz=0): 只走紧邻 8 格 —— 长距离"跳"过去会跨过窄障碍/窄缝(中间格没检查)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            add(dx, dy, 0)
    # 上下台阶(dz≠0): 允许抬腿迈到大够得着距离; 这是步态动作, 脚是抬起越过的,
    # 不要求中间格可走(真正的落脚点由路径上的下一个路点保证)
    for dz in range(-down, up + 1):
        if dz == 0:
            continue
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                add(dx, dy, dz)
        if reach > 1:
            for dx in range(-reach, reach + 1):
                for dy in range(-reach, reach + 1):
                    if max(abs(dx), abs(dy)) == reach:      # 只取最外圈
                        add(dx, dy, dz)
    return offs


def _graph(trav, risk, res, robot, cost, ground_height=None):
    ids = np.full(trav.shape, -1, np.int64)
    if not trav.any():
        return sparse.csr_matrix((0, 0)), ids
    ids[trav] = np.arange(int(trav.sum()))
    rows, cols, vals = [], [], []
    nx, ny, nz = trav.shape
    for dx, dy, dz, step in _neighbor_offsets(res, robot):
        if abs(dx)>=nx or abs(dy)>=ny or abs(dz)>=nz:
            continue
        us = (slice(max(0, -dx), nx - max(0, dx)),
              slice(max(0, -dy), ny - max(0, dy)),
              slice(max(0, -dz), nz - max(0, dz)))
        vs = (slice(max(0, dx), nx - max(0, -dx)),
              slice(max(0, dy), ny - max(0, -dy)),
              slice(max(0, dz), nz - max(0, -dz)))
        a, b = ids[us], ids[vs]
        ok = (a >= 0) & (b >= 0)
        if robot.step_height_limit > 0:
            if ground_height is None:
                ok &= abs(dz) * res < robot.step_height_limit - 1e-6
            else:
                rise = ground_height[vs[:2]] - ground_height[us[:2]]
                ok &= (np.isfinite(rise) & (np.abs(rise) < robot.step_height_limit - 1e-6))[:, :, None]
        if not ok.any():
            continue
        if ground_height is not None and (abs(dx)>1 or abs(dy)>1):
            # A reachable endpoint cannot license hopping across an unknown pit
            # or a taller intermediate step. Inspect the measured support chain.
            previous = ground_height[us[:2]]
            safe = np.isfinite(previous)
            offsets = np.unique(np.rint(np.linspace([0,0],[dx,dy],
                2*max(abs(dx),abs(dy))+1)).astype(int),axis=0)
            # np.unique sorts offsets; retain actual progress along the edge.
            offsets = sorted(offsets,key=lambda ij:ij[0]*dx+ij[1]*dy)
            for ox,oy in offsets[1:]:
                xs = slice(us[0].start+ox,us[0].stop+ox)
                ys = slice(us[1].start+oy,us[1].stop+oy)
                current = ground_height[xs,ys]
                rise = current-previous
                safe &= np.isfinite(current)
                safe &= (rise <= robot.step_up+1e-6) & (-rise <= robot.step_down+1e-6)
                if robot.step_height_limit>0:
                    safe &= abs(rise)<robot.step_height_limit-1e-6
                previous = current
            ok &= safe[:,:,None]
        if not ok.any():
            continue
        a, b = a[ok], b[ok]
        w = step * (1.0 + cost.slope_cost * abs(dz)) + 0.5 * (risk[us][ok] + risk[vs][ok])
        rows += [a, b]
        cols += [b, a]
        vals += [w, w]
    n = int(trav.sum())
    if not vals:
        return sparse.csr_matrix((n, n)), ids
    g = sparse.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))),
                          shape=(n, n))
    return g, ids


def _nearest_node(ids, trav, seed_idx, xy_radius=8, z_radius=12, prefer_low=True):
    """把起点/终点吸附到最近的可通行体素: 水平按切比雪夫环由近到远, 竖直给足范围。"""
    nx, ny, nz = trav.shape
    sx, sy, sz = (int(v) for v in seed_idx)
    for r in range(0, xy_radius + 1):
        x0, x1 = max(0, sx - r), min(nx, sx + r + 1)
        y0, y1 = max(0, sy - r), min(ny, sy + r + 1)
        z0, z1 = max(0, sz - z_radius), min(nz, sz + z_radius + 1)
        sub = trav[x0:x1, y0:y1, z0:z1]
        if not sub.any():
            continue
        xi, yi, zi = np.nonzero(sub)
        wx, wy, wz = xi + x0, yi + y0, zi + z0
        d = np.hypot(wx - sx, wy - sy) + (0.5 * np.abs(wz - sz) if prefer_low else 0.0)
        k = int(np.argmin(d))
        return int(ids[wx[k], wy[k], wz[k]]), np.array([wx[k], wy[k], wz[k]])
    return None, None


def plan_path(vmap, start, goal, robot: RobotModel | None = None, cost: CostModel | None = None,
              region_margin=(12.0, 30.0), extra_preblocked=None, extra_free=None,
              layers: Layers | None = None, max_nodes=3000000):
    """返回 (path Nx3 世界坐标 | None, info dict)。

    start/goal 是世界坐标 (x,y,z); z 通常给机器人当前高度或地面高度。
    """
    robot = robot or RobotModel()
    cost = cost or CostModel()
    start = np.asarray(start, float).ravel()[:3]
    goal = np.asarray(goal, float).ravel()[:3]
    lo_map,hi_map = vmap.bounds
    for name,point in (('起点',start),('终点',goal)):
        if not np.isfinite(point).all() or np.any(point[:2]<lo_map[:2]) or np.any(point[:2]>=hi_map[:2]):
            return None,dict(reason=name+'在地图 XY 范围外')
        if vmap.ground_height is not None:
            i,j = vmap.world_to_idx(point)[:2]
            if not np.isfinite(vmap.ground_height[i,j]):
                return None,dict(reason=name+'缺少可信地面支撑')
    tried = []
    for margin in region_margin:
        # 竖直方向必须留出"脚下支撑"和"头上净空", 否则天花板/台阶会被裁掉
        lo = np.minimum(start, goal) - [margin, margin, robot.support_depth + 0.5]
        hi = np.maximum(start, goal) + [margin, margin, robot.body_height + 0.5]
        extra = extra_preblocked
        ef = extra_free
        if layers is None:
            sub, sl = crop(vmap, lo, hi, return_slices=True)
            if extra is not None and extra.shape == vmap.shape:
                extra = extra[sl]                      # 外部禁行层跟着 ROI 一起裁
            if ef is not None and ef.shape == vmap.shape:
                ef = ef[sl]                            # 外部"挖空"层同样跟着裁
        else:
            sub = vmap
        lay = layers or build_layers(sub, robot, cost, extra_preblocked=extra, extra_free=ef)
        if lay.traversable.sum() > max_nodes:
            raise ValueError(f'可通行体素过多({int(lay.traversable.sum())}), 把 res 调大或缩小规划范围')
        if not lay.traversable.any():
            tried.append(dict(margin=margin, reason='这个范围内没有可通行体素'))
            continue
        si = sub.world_to_idx(start)
        gi = sub.world_to_idx(goal)
        # 起点若在地面下方/上方几格, 允许在 z 上搜索
        si[2] = min(max(si[2], 0), sub.shape[2] - 1)
        gi[2] = min(max(gi[2], 0), sub.shape[2] - 1)
        ids = np.full(lay.traversable.shape,-1,np.int64)
        ids[lay.traversable] = np.arange(int(lay.traversable.sum()))
        z_rad = int(np.ceil((robot.body_height + 0.5) / sub.res))
        src, src_idx = _nearest_node(ids, lay.traversable, si, xy_radius=max(8, int(round(1.0 / sub.res))),
                                     z_radius=z_rad)
        dst, dst_idx = _nearest_node(ids, lay.traversable, gi, xy_radius=max(8, int(round(1.0 / sub.res))),
                                     z_radius=z_rad)
        info = dict(margin=margin, nodes=int(lay.traversable.sum()),
                    start_snap=None if src_idx is None else (sub.idx_to_world(src_idx)).round(3).tolist(),
                    goal_snap=None if dst_idx is None else (sub.idx_to_world(dst_idx)).round(3).tolist())
        if src is None:
            tried.append(dict(info, reason='起点附近没有可通行体素'))
            continue
        if dst is None:
            tried.append(dict(info, reason='终点附近没有可通行体素'))
            continue
        endpoints = sub.idx_to_world(np.array([src_idx,dst_idx]))
        direct = _supported_segment(endpoints[0],endpoints[1],lay.traversable,sub.res,
                                    sub.origin,robot,sub.ground_height)
        if direct is not None:
            xyz = tracking_path(endpoints,lay.traversable,sub.res,sub.origin,
                                robot=robot,ground=sub.ground_height)
            length=float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum())
            info.update(cost=length,waypoints=len(xyz),length=length,route='direct')
            return xyz,info
        g, ids = _graph(lay.traversable, lay.risk, sub.res, robot, cost, sub.ground_height)
        dist, pred = dijkstra(g, directed=True, indices=int(src), return_predecessors=True)
        if not np.isfinite(dist[int(dst)]):
            tried.append(dict(info, reason='不连通(可能被台阶/墙/矮空间隔开)'))
            continue
        nodes, cur = [], int(dst)
        while cur != int(src) and cur >= 0:
            nodes.append(cur)
            cur = int(pred[cur])
        nodes.append(int(src))
        nodes.reverse()
        xyz = sub.idx_to_world(np.argwhere(lay.traversable)[nodes])
        # Simplify before smoothing; retain the rounded, dense tracking path.
        xyz = simplify(xyz, sub.res, trav=lay.traversable, origin=sub.origin)
        xyz = smooth_path(xyz, lay.traversable, sub.res, origin=sub.origin, pen=lay.risk,
                          robot=robot, ground=sub.ground_height)
        info.update(cost=float(dist[int(dst)]), waypoints=int(len(xyz)),
                    route='detour',
                    length=float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()))
        return xyz, info
    return None, dict(attempts=tried)


def _seg_ok(p, q, trav, res, origin):
    """线段上每个采样点都必须是可通行体素(不允许切过踢面/边缘)。

    必须用 (世界坐标 - origin)/res 算下标: 早先写成 floor(世界坐标/res), 等于假定原点在
    (0,0,0); 原点非零的地图(y/z 偏移)整段检查都会错位, 路径就会斜切踢面。
    """
    n = max(2, int(np.linalg.norm(q - p) / (res * 0.25)) + 1)   # 0.5 格会从角上擦过去
    t = np.linspace(0, 1, n)[:, None]
    pts = p * (1 - t) + q * t
    idx = np.floor((pts - np.asarray(origin, float)) / res).astype(int)
    if np.any(idx < 0) or np.any(idx >= np.asarray(trav.shape)):
        return False
    return bool(trav[idx[:, 0], idx[:, 1], idx[:, 2]].all())


def _supported_segment(p,q,trav,res,origin,robot=None,ground=None):
    """Straight XY with dense verified support, body clearance and step checks."""
    p,q=np.asarray(p,float),np.asarray(q,float)
    if robot is None:
        return np.array([p,q]) if _seg_ok(p,q,trav,res,origin) else None
    n=max(2,int(np.ceil(np.linalg.norm(q-p)/(res*.25)))+1)
    pts=p+(q-p)*np.linspace(0,1,n)[:,None]
    ij=np.floor((pts[:,:2]-np.asarray(origin)[:2])/res).astype(int)
    if np.any(ij<0) or np.any(ij>=np.asarray(trav.shape[:2])):return None
    stand=trav[tuple(ij.T)]
    if not stand.any(axis=1).all():return None
    zz=origin[2]+(np.arange(trav.shape[2])+.5)*res
    reference=pts[:,2] if ground is None else ground[tuple(ij.T)]+res*.5
    chosen=np.argmin(np.where(stand,abs(zz[None,:]-reference[:,None]),np.inf),axis=1)
    z=zz[chosen]
    if ground is None and np.any(abs(z-pts[:,2])>max(robot.step_up,robot.step_down)+res):return None
    pts[:,2]=z
    heights=z if ground is None else ground[tuple(ij.T)]
    if not np.isfinite(heights).all():return None
    dz=np.diff(heights)
    if np.any(dz>robot.step_up+1e-6) or np.any(-dz>robot.step_down+1e-6):return None
    if robot.step_height_limit>0 and np.any(abs(dz)>=robot.step_height_limit-1e-6):return None
    return pts


def smooth_path(path, trav, res, origin=(0, 0, 0), pen=None, window=None, iters=60,
                robot=None, ground=None):
    """先抄近路(逐段拉直, 每段都过可通行检查), 再向邻居中点收拢圆角。

    没有这一步, A* 出来的路径会沿代价带锯齿前进; 加上之后既短又顺。
    """
    if len(path) <= 2:
        return tracking_path(path, trav, res, origin, pen, robot=robot, ground=ground)
    keep, i = [0], 0
    while i < len(path) - 1:
        j = len(path)-1 if window is None else min(i+window,len(path)-1)
        while j > i + 1 and _supported_segment(path[i],path[j],trav,res,origin,robot,ground) is None:
            j -= 1
        keep.append(j)
        i = j
    pts = path[keep].astype(float)

    def penalty(p):
        if pen is None:
            return 0.0
        i = np.clip(np.floor((p - np.asarray(origin, float)) / res).astype(int),
                    0, np.asarray(pen.shape) - 1)
        return float(pen[i[0], i[1], i[2]])

    for _ in range(iters):
        moved = False
        for k in range(1, len(pts) - 1):
            cand = pts[k] + 0.5 * (0.5 * (pts[k - 1] + pts[k + 1]) - pts[k])
            if _supported_segment(pts[k-1],cand,trav,res,origin,robot,ground) is not None and \
                    _supported_segment(cand,pts[k+1],trav,res,origin,robot,ground) is not None and \
                    penalty(cand) <= penalty(pts[k]) + 1e-6:   # 只往代价不升的方向抹平
                pts[k] = cand
                moved = True
        if not moved:
            break
    return tracking_path(pts, trav, res, origin, pen, robot=robot, ground=ground)


def tracking_path(path, trav, res, origin=(0, 0, 0), pen=None, corner_distance=.8,
                  robot=None, ground=None):
    """Collision-checked quadratic corner fillets and <=0.1m XY tracking samples.

    Preserve non-flat step edges: their between-footstep segments need not be
    standable. Never invent intermediate footholds across such a transition.
    """
    path = np.asarray(path, float)
    if len(path) < 2:
        return path.copy()
    spacing = min(float(res), .1)
    origin=np.asarray(origin,float)

    def supported(pts):
        """Project onto existing safe support, preserving actual step limits."""
        pts=np.asarray(pts,float).copy()
        if robot is None:
            return pts if all(_seg_ok(p,q,trav,res,origin) for p,q in zip(pts[:-1],pts[1:])) else None
        ij=np.floor((pts[:,:2]-origin[:2])/res).astype(int)
        if np.any(ij<0) or np.any(ij>=np.asarray(trav.shape[:2])):return None
        for k,(i,j) in enumerate(ij):
            zs=origin[2]+(np.flatnonzero(trav[i,j])+.5)*res
            if not len(zs):return None
            reference=pts[k,2] if ground is None else ground[i,j]+res*.5
            height=zs[np.argmin(abs(zs-reference))]
            if ground is None and abs(height-pts[k,2])>max(robot.step_up,robot.step_down)+res:return None
            pts[k,2]=height
        heights=pts[:,2] if ground is None else ground[tuple(ij.T)]
        if not np.isfinite(heights).all():return None
        dz=np.diff(heights)
        if np.any(dz>robot.step_up+1e-6) or np.any(-dz>robot.step_down+1e-6):return None
        if robot.step_height_limit>0 and np.any(abs(dz)>=robot.step_height_limit-1e-6):return None
        return pts

    def segment(p,q):
        n=max(1,int(np.ceil(np.linalg.norm(q-p)/spacing)))
        return supported(p+(q-p)*np.linspace(0.,1.,n+1)[:,None])

    rounded = [path[0]]
    for k in range(1, len(path)-1):
        a,b,c = path[k-1:k+2]
        incoming,outgoing = b-a,c-b
        li,lo = np.linalg.norm(incoming),np.linalg.norm(outgoing)
        accepted = False
        height_limit=res*.25 if robot is None else max(robot.step_up,robot.step_down)+res
        if li > 1e-6 and lo > 1e-6 and np.ptp([a[2],b[2],c[2]]) < height_limit:
            distance = min(corner_distance, .35*li, .35*lo)
            while distance >= spacing*.1:
                start,end = b-incoming/li*distance,b+outgoing/lo*distance
                n = max(13,int(np.ceil(2*distance/(spacing*.5)))+1)
                t = np.linspace(0.,1.,n)[:,None]
                curve = (1-t)**2*start + 2*(1-t)*t*b + t*t*end
                candidate=supported(curve)
                safe = candidate is not None and segment(rounded[-1],candidate[0]) is not None
                if safe:curve=candidate
                if safe and pen is not None:
                    ii=np.floor((curve-np.asarray(origin))/res).astype(int)
                    old=np.floor((np.array([a,b,c])-np.asarray(origin))/res).astype(int)
                    safe = pen[tuple(ii.T)].max() <= pen[tuple(old.T)].max()+1e-6
                if safe:
                    rounded.extend(curve);accepted=True;break
                distance *= .5
        if not accepted:
            rounded.append(b)
    rounded.append(path[-1])
    output=[rounded[0]]
    for p,q in zip(rounded[:-1],rounded[1:]):
        length=np.linalg.norm(q-p)
        if length < 1e-9:
            continue
        # Add samples only when the complete segment is a safe support surface.
        samples=segment(p,q)
        output.extend(samples[1:] if samples is not None else [q])
    return np.asarray(output)


def _segment_hits(p, q, vmap):
    """线段是否穿过占据体素。"""
    n = max(2, int(np.linalg.norm(q - p) / (vmap.res * 0.5)) + 1)
    t = np.linspace(0, 1, n)[:, None]
    pts = p * (1 - t) + q * t
    idx = np.clip(vmap.world_to_idx(pts), 0, np.asarray(vmap.shape) - 1)
    return bool(vmap.grid[idx[:, 0], idx[:, 1], idx[:, 2]].any())


def simplify(path, res, tol=1.5, vmap=None, trav=None, origin=(0, 0, 0)):
    """去掉共线的中间点。

    检查必须用**可通行体素**(含机体净空/边缘安全带), 不能只查"穿过占据体素":
    否则简化出来的直线会斜切踢面/贴边 —— 路点在可通行格上, 但线段不是机体安全的。
    """
    if len(path) <= 2:
        return path
    keep = [0]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            p, q = path[i], path[j]
            seg = q - p
            n = np.linalg.norm(seg)
            if n < 1e-9:
                break
            t = np.clip(((path[i + 1:j] - p) @ seg) / (n * n), 0, 1)
            d = np.linalg.norm(path[i + 1:j] - (p + t[:, None] * seg), axis=1)
            free = (trav is not None and _seg_ok(p, q, trav, res, origin)) or \
                   (trav is None and (vmap is None or not _segment_hits(p, q, vmap)))
            if d.max() <= tol * res and free:
                break
            j -= 1
        keep.append(j)
        i = j
    return path[keep]


def path_clearance(path, vmap, robot: RobotModel | None = None, sample=0.05):
    """路径的**水平**离障(米): 只看机体各段所在高度, 不算脚下地面与脚能迈过的高度。

    与建层时的分段圆柱口径一致, 直接量到最近占据体素会把地板/矮坎算进去, 没意义。
    """
    if len(path) == 0:
        return np.inf
    robot = robot or RobotModel()
    occ = vmap.grid.astype(bool)
    # 只统计"机体高度范围内"的占据(脚能盖过的层跳过): 头顶以上的结构不算
    k0 = max(0, int(np.floor(robot.foot_clearance / vmap.res)))
    k1 = max(k0 + 1, int(np.ceil(robot.body_height / vmap.res)))
    cs = np.cumsum(occ, axis=2, dtype=np.int32)
    cs = np.concatenate([np.zeros(cs.shape[:2] + (1,), np.int32), cs], axis=2)
    zi = np.arange(occ.shape[2])
    body_band = (cs[:, :, np.minimum(zi + k1 + 1, occ.shape[2])] -
                 cs[:, :, np.minimum(zi + k0, occ.shape[2])]) > 0
    n = max(2, int(np.linalg.norm(np.diff(path, axis=0), axis=1).sum() / sample))
    t = np.linspace(0, len(path) - 1, n)
    i = np.clip(t.astype(int), 0, len(path) - 2)
    f = (t - i)[:, None]
    pts = path[i] * (1 - f) + path[i + 1] * f
    idx = np.clip(vmap.world_to_idx(pts), 0, np.asarray(vmap.shape) - 1)
    cache, best = {}, np.inf
    for x, y, z in idx:
        k = min(int(z), vmap.shape[2] - 1)
        if k not in cache:
            cache[k] = ndimage.distance_transform_edt(~body_band[:, :, k]) * vmap.res
        best = min(best, float(cache[k][x, y]))
    return best
