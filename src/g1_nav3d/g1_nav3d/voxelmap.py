"""三维体素地图: 读 PCD / 点云 -> 3D 格栅, 保存/加载, 栅格查询。

约定(和 g1_nav 的 pcd_to_map 一致, 只是多一个 z 轴):
    grid 是 uint8 的 (nx, ny, nz) 数组, 1 = 占据, 0 = 空(未观测/自由)
    origin 是体素 (0,0,0) 的最小角世界坐标(米), res 是体素边长(米)
    x/y 与输入点云同向同原点, 不做翻转; map 坐标系与 FAST-LIO 定位一致
"""
from __future__ import annotations

import os
import numpy as np
import yaml

OCC = 1
FREE = 0

# 地图文件格式版本。
#   v1: 只有 grid/res/origin/frame_id
#   v2: 额外写入 format_version / meta 校验字段, 载入时做一致性检查(见 VoxelMap.load)
#   v3: ground_height 中 NaN 表示未知支撑; 旧读取器应拒绝而不是忽略此约束
FORMAT_VERSION = 3

# OctoMap 二进制 OcTree(.bt)常量: 树深 16, 所以键 = floor(p/res) + 32768, 覆盖 ±3276.8 m @0.1 m
OCTOMAP_DEPTH = 16
OCTOMAP_MAX_VAL = 1 << (OCTOMAP_DEPTH - 1)
OCTOMAP_HEADER = ('# Octomap OcTree binary file\n'
                  '# (feel free to add / change comments, but leave the first line as it is!)\n'
                  '#\n')


def read_pcd(path):
    """读 ASCII 或 binary 的 PCD, 只取 xyz, 返回 (N,3) float64。"""
    with open(path, 'rb') as f:
        fields = sizes = types = counts = npts = data = None
        while True:
            raw = f.readline()
            if not raw:
                raise ValueError('PCD 头里没有 DATA 行')
            line = raw.decode('ascii', 'replace').strip()
            if not line or line.startswith('#'):
                continue
            key, _, val = line.partition(' ')
            key = key.strip().upper()
            if key == 'FIELDS':
                fields = val.split()
            elif key == 'SIZE':
                sizes = [int(v) for v in val.split()]
            elif key == 'TYPE':
                types = val.split()
            elif key == 'COUNT':
                counts = [int(v) for v in val.split()]
            elif key == 'POINTS':
                npts = int(val.split()[0])
            elif key == 'DATA':
                data = val.strip().lower()
                break
        if not fields or npts is None:
            raise ValueError('PCD 头缺 FIELDS/POINTS')
        counts = counts or [1] * len(fields)
        if not {'x', 'y', 'z'} <= set(fields):
            raise ValueError('PCD 缺 x/y/z 字段')
        if data == 'binary_compressed':
            raise ValueError('binary_compressed 暂不支持, 先用 pcl_convert_pcd_ascii_binary 转 binary')
        names = [f'f{i}' for i in range(len(fields))]
        if data == 'binary':
            dt = np.dtype([(nm, {'F': 'f', 'U': 'u', 'I': 'i'}[t] + str(s), (c,) if c > 1 else ())
                           for nm, s, t, c in zip(names, sizes, types, counts)])
            rec = np.frombuffer(f.read(npts * dt.itemsize), dtype=dt, count=npts)
            cols = {n: np.asarray(rec[names[fields.index(n)]], dtype=np.float64).reshape(npts, -1)[:, 0]
                    for n in ('x', 'y', 'z')}
        elif data == 'ascii':
            offs = np.cumsum([0] + counts)
            arr = np.loadtxt(f, dtype=np.float64, ndmin=2)
            cols = {n: arr[:, offs[fields.index(n)]] for n in ('x', 'y', 'z')}
        else:
            raise ValueError(f'不认识的 PCD DATA 类型: {data}')
        pts = np.stack([cols['x'], cols['y'], cols['z']], 1)
    return pts[np.isfinite(pts).all(axis=1)]


def fit_floor_plane(pts, band=0.6, iters=4, cell=5.0, min_points=20):
    """稳健拟合地面平面 z = a x + b y + c。

    先按 cell 米分区, 每区取"低位中位数"当局部地面(丢掉墙/家具/天花板),
    再用 ±band 的格子迭代最小二乘。返回 (coef, (xc, yc, zc, inlier_mask))。
    分区高度本身也有用: 多层/坡地时它不会收敛到一个平面, 看它的分布就知道。
    """
    x0, y0, cell, g = floor_height_grid(pts, cell=cell, min_points=min_points)
    ii, jj = np.nonzero(np.isfinite(g))
    if len(ii) < 12:
        raise ValueError(f'地面格子只有 {len(ii)} 个, 没法拟合平面(点云太稀或地面太少)')
    xc = x0 + (ii + 0.5) * cell
    yc = y0 + (jj + 0.5) * cell
    zc = g[ii, jj].astype(float)
    m = np.abs(zc - np.median(zc)) < band
    coef = np.array([0.0, 0.0, float(np.median(zc))])
    for _ in range(iters):
        if m.sum() < 6:
            break
        A = np.column_stack([xc[m], yc[m], np.ones(int(m.sum()))])
        coef, *_ = np.linalg.lstsq(A, zc[m], rcond=None)
        resid = zc - (xc * coef[0] + yc * coef[1] + coef[2])
        m = np.abs(resid) < band
    return coef, (xc, yc, zc, m)


def level_transform(pts, **kw):
    """把地面转到水平: 返回 4x4 变换 M(原图坐标 -> 找平坐标)和诊断信息。

    找平坐标里地面 z=0, 便于"地面支撑/台阶高度"这套判据直接用。
    """
    coef, (xc, yc, zc, m) = fit_floor_plane(pts, **kw)
    a, b, c = coef
    n = np.array([-a, -b, 1.0])
    n /= np.linalg.norm(n)
    zaxis = np.array([0.0, 0.0, 1.0])
    v = np.cross(n, zaxis)
    s, co = np.linalg.norm(v), float(np.dot(n, zaxis))
    if s < 1e-12:
        R = np.eye(3)
    else:
        vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        R = np.eye(3) + vx + vx @ vx * ((1 - co) / (s * s))
    c0 = np.array([xc[m].mean(), yc[m].mean(), 0.0])
    c0[2] = a * c0[0] + b * c0[1] + c          # 取平面上的点, 旋转后就落在同一个高度
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = -R @ c0                         # 让地面在找平后落到 z=0
    zl = (np.column_stack([xc[m], yc[m], zc[m]]) @ R.T + M[:3, 3])[:, 2]
    info = dict(tilt_deg=float(np.degrees(np.arccos(np.clip(co, -1, 1)))),
                roll_deg=float(np.degrees(np.arctan2(-b, 1.0))),
                pitch_deg=float(np.degrees(np.arctan2(a, 1.0))),
                floor_z_orig=float(c0[2]), plane=[float(v) for v in coef],
                floor_cells=int(len(zc)), inlier_cells=int(m.sum()),
                floor_rms=float(np.sqrt((zl ** 2).mean())))
    return M, info


def floor_height_grid(pts, cell=2.0, min_points=10):
    """按 cell 米分区统计地面高度(每区最低 30% 点的中位数)。返回 (x0,y0,cell,grid)。"""
    pts = np.asarray(pts, float)
    x0, y0 = float(pts[:, 0].min()), float(pts[:, 1].min())
    ix = np.floor((pts[:, 0] - x0) / cell).astype(int)
    jy = np.floor((pts[:, 1] - y0) / cell).astype(int)
    nx, ny = int(ix.max()) + 1, int(jy.max()) + 1
    key = ix * ny + jy
    order = np.argsort(key, kind='stable')
    key_s, z_s = key[order], pts[order, 2]
    uniq, starts = np.unique(key_s, return_index=True)
    ends = np.append(starts[1:], len(key_s))
    flat = np.full(nx * ny, np.nan, np.float32)
    for k, b, e in zip(uniq, starts, ends):
        seg = z_s[b:e]
        if len(seg) >= min_points:
            n_low = max(3, int(len(seg) * 0.3))
            flat[k] = np.median(np.partition(seg, n_low - 1)[:n_low])
    g = flat.reshape(nx, ny)
    return x0, y0, float(cell), g


class VoxelMap:
    def __init__(self, grid, res, origin, frame_id='map', meta=None, ground_height=None):
        self.grid = np.ascontiguousarray(grid, dtype=np.uint8)
        self.res = float(res)
        self.origin = np.asarray(origin, dtype=float).reshape(3)
        self.frame_id = frame_id
        self.meta = dict(meta or {})
        self.ground_height = None if ground_height is None else np.asarray(ground_height,np.float32)
        if self.ground_height is not None and self.ground_height.shape != self.shape[:2]:
            raise ValueError('ground_height shape must match map XY shape')

    # ---------- 基本信息 ----------
    @property
    def shape(self):
        return self.grid.shape

    @property
    def bounds(self):
        return self.origin, self.origin + np.asarray(self.shape) * self.res

    def stats(self):
        n = int(self.grid.sum())
        lo, hi = self.bounds
        cells = int(np.prod(self.shape))
        return dict(shape=tuple(int(v) for v in self.shape), res=self.res,
                    origin=[float(v) for v in self.origin],
                    occupied=n, occupied_ratio=round(n / max(1, cells), 6), cells=cells,
                    extent=[round(float(v), 2) for v in (hi - lo)],
                    memory_mb=round(cells / 1e6, 1))

    # ---------- 坐标换算 ----------
    def world_to_idx(self, pts):
        return np.floor((np.asarray(pts, dtype=float) - self.origin) / self.res).astype(np.int64)

    def idx_to_world(self, idx):
        """体素中心的世界坐标。"""
        return self.origin + (np.asarray(idx, dtype=float) + 0.5) * self.res

    # ---------- 构造 ----------
    @classmethod
    def from_points(cls, pts, res=0.1, frame_id='map', pad_xy=0.5,
                    z_min=None, z_max=None, z_margin=0.3, max_cells=60000000):
        """点云 -> 3D 格栅。z 只保留 [z_min, z_max] 这一段(不需要存几百米高)。"""
        pts = np.asarray(pts, dtype=float)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts) == 0:
            raise ValueError('点云为空')
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        z_lo = lo[2] if z_min is None else float(z_min)
        z_hi = hi[2] if z_max is None else float(z_max)
        origin = np.floor((np.array([lo[0] - pad_xy, lo[1] - pad_xy, z_lo - z_margin])) / res) * res
        top = np.array([hi[0] + pad_xy, hi[1] + pad_xy, z_hi + z_margin])
        shape = np.floor((top - origin) / res).astype(int) + 1
        if int(np.prod(shape)) > max_cells:
            raise ValueError(f'格栅 {shape.tolist()} 太大({int(np.prod(shape)) / 1e6:.0f}M 格), '
                             f'把 res 调大(当前 {res})或先裁剪点云')
        keep = (pts[:, 2] >= z_lo - z_margin) & (pts[:, 2] <= z_hi + z_margin)
        idx = np.floor((pts[keep] - origin) / res).astype(int)
        np.clip(idx, 0, shape - 1, out=idx)
        grid = np.zeros(shape, dtype=np.uint8)
        grid[idx[:, 0], idx[:, 1], idx[:, 2]] = OCC
        meta = dict(source_points=int(len(pts)), used_points=int(keep.sum()),
                    clipped_points=int((~keep).sum()), z_band=[round(float(z_lo), 2), round(float(z_hi), 2)])
        return cls(grid, res, origin, frame_id, meta)

    # ---------- 存取 ----------
    def save(self, prefix):
        prefix = os.path.expanduser(prefix)
        d = os.path.dirname(os.path.abspath(prefix))
        os.makedirs(d, exist_ok=True)
        extra = {} if self.ground_height is None else {'ground_height':self.ground_height}
        version = 2 if self.ground_height is None else 3
        np.savez_compressed(prefix + '.npz', grid=self.grid, origin=self.origin,
                            res=np.array([self.res]), frame_id=np.array([self.frame_id]),
                            format_version=np.array([version]), **extra)
        yaml.safe_dump(dict(format_version=version,
                            grid_file=os.path.basename(prefix) + '.npz', frame_id=self.frame_id,
                            resolution=self.res, origin=[float(v) for v in self.origin],
                            shape=[int(v) for v in self.shape], meta=self.meta),
                       open(prefix + '.yaml', 'w'), sort_keys=False)
        return prefix + '.yaml'

    @classmethod
    def load(cls, path, check=True):
        """载入地图。check=True 时做格式版本 + npz/yaml 一致性检查(推荐)。"""
        path = os.path.expanduser(path)
        if path.endswith(('.bt', '.ot')):
            return cls.from_octomap(path)
        if path.endswith('.npz'):
            sidecar = os.path.splitext(path)[0]+'.yaml'
            if os.path.isfile(sidecar):
                candidate = yaml.safe_load(open(sidecar))
                if os.path.basename(candidate.get('grid_file','')) != os.path.basename(path):
                    raise ValueError('NPZ sidecar does not reference this grid file')
                path = sidecar
        if path.endswith(('.yaml', '.yml')):
            cfg = yaml.safe_load(open(path))
            meta = cfg.get('meta', {})
            ver = int(cfg.get('format_version', 1))
            path = os.path.join(os.path.dirname(os.path.abspath(path)), cfg['grid_file'])
        else:
            cfg, ver, meta = None, None, {}
        z = np.load(path)
        if 'format_version' in z.files:
            archive_version = int(z['format_version'][0])
            if check and ver is not None and ver != archive_version:
                raise ValueError('YAML/NPZ format versions disagree')
            ver = archive_version
        elif ver is None:
            ver = 1
        if check:
            if ver > FORMAT_VERSION:
                raise ValueError(
                    f'地图 {path} 的格式版本 v{ver} 比本包支持的 v{FORMAT_VERSION} 新, '
                    f'请升级 g1_nav3d 或重新用 tools/build_map.py 生成')
            if cfg is not None:
                _check_consistency(cfg, z, path)
        return cls(z['grid'], float(z['res'][0]), z['origin'], str(z['frame_id'][0]), meta,
                   z['ground_height'] if 'ground_height' in z.files else None)

    # ---------- OctoMap 互转(.bt) ----------
    def to_octomap(self, path, free=None):
        """写出标准 OctoMap 二进制 OcTree(.bt), 可被 octomap 系工具/RViz Octomap 直接读。

        free 不给: 只写占据体素, 其余当未知 —— 文件小, 但只有"占据/未知"两态。
        free 给一个同形状的 bool 层(哪些格子是"已观测到是空的"): 写出占据/自由/未知
        三态, 这才是完整的三维占用体积(ray casting 出来的 OctoMap 就是这个形态)。
        真实的 ray casting 本包不做(我们只存占据), 所以 free 一般来自"同源 2D 图的
        可走区域 × 一段高度"这类外部信息。
        坐标约定与 octomap 相同: 叶键 k = floor(p/res) + 32768, 即体素 i 的世界中心
        = (i + 0.5)·res。当建图原点不是 res 的整数倍时, 导出会对齐到 octomap 栅格
        (亚体素 <res/2 的平移), 这个位移会在返回值里给出。
        """
        if self.ground_height is not None:
            raise ValueError('局部地面约束不能保存在 .bt; 请使用完整 YAML/NPZ 地图')
        path = os.path.expanduser(path)
        idx = np.argwhere(self.grid > 0).astype(np.int64)
        if len(idx) == 0:
            raise ValueError('地图里没有占据体素, 没法导出 OctoMap')
        shift = np.floor(self.origin / self.res + 0.5).astype(np.int64)
        leaf = idx + shift + OCTOMAP_MAX_VAL
        fidx = None
        if free is not None:
            fidx = (np.argwhere(np.asarray(free, bool) & (self.grid == 0)).astype(np.int64)
                    + shift + OCTOMAP_MAX_VAL)
            if len(fidx) == 0:
                fidx = None
        if leaf.min() < 0 or leaf.max() >= 2 * OCTOMAP_MAX_VAL:
            raise ValueError('超出 OctoMap 坐标范围(±3276.8 m @0.1 m), 先把地图裁到作业区')
        data, size, extra = _octomap_encode(leaf, self.res, free_idx=fidx)
        with open(path, 'wb') as f:
            f.write(OCTOMAP_HEADER.encode('ascii'))
            f.write(f'id OcTree\nsize {size}\nres {self.res:g}\ndata\n'.encode('ascii'))
            f.write(data)
        # 顺手写一份同名 .yaml: 把 meta(特别是 level_transform 找平变换)存下来。
        # 这样别人拿到 .bt 时, 我们的工具还能知道"这份图是在哪个坐标系里"。
        side = os.path.splitext(path)[0] + '.yaml'
        keys = ('level_transform', 'level_info', 'flip_z', 'source_pcd', 'source_2d_map',
                'source_world', 'z_band', 'used_points', 'source_octomap')
        meta = {k: self.meta[k] for k in keys if k in self.meta}
        yaml.safe_dump(dict(format_version=FORMAT_VERSION, grid_file=os.path.basename(path),
                            frame_id=self.frame_id, resolution=self.res,
                            origin=[float(v) for v in self.origin],
                            shape=[int(v) for v in self.shape],
                            octomap_size=int(size), meta=meta),
                       open(side, 'w'), sort_keys=False)
        extra.update(path=path, bytes=len(data), leaves=int(len(leaf)),
                     free_leaves=0 if fidx is None else int(len(fidx)),
                     offset_m=[float(v) for v in (self.origin - shift * self.res)])
        extra['yaml'] = side
        return extra

    @classmethod
    def from_octomap(cls, path, res=None, frame_id='map', max_cells=60000000, pad=0.0):
        """读标准 OctoMap .bt -> VoxelMap。res 缺省时用文件里的分辨率(可给更粗的值降内存)。

        如果同目录有同名 .yaml(我们导出 .bt 时会顺手写一份), 就把里面的 meta 一起读回来 ——
        这样"找平坐标变换"这类信息不会丢, 规划节点可以直接吃 .bt。
        """
        path = os.path.expanduser(path)
        grid, res_out, origin, info = read_octomap_bt(path, res=res, max_cells=max_cells, pad=pad)
        side = os.path.splitext(path)[0] + '.yaml'
        meta = dict(info)
        if os.path.isfile(side):
            try:
                cfg = yaml.safe_load(open(side)) or {}
                meta.update(cfg.get('meta', {}))
                meta['from_octomap'] = os.path.basename(path)
                meta['sidecar'] = os.path.basename(side)
                frame_id = cfg.get('frame_id', frame_id)
            except Exception:
                pass
        return cls(grid, res_out, origin, frame_id, meta=meta)

    def __repr__(self):
        s = self.stats()
        return (f'VoxelMap(shape={s["shape"]}, res={s["res"]}, 占据={s["occupied"]}, '
                f'{s["memory_mb"]}MB)')


def _check_consistency(cfg, z, path):
    """yaml 元数据与 npz 实际内容必须一致(防止手改/半途写入的地图被当成好图用)。"""
    shape = [int(v) for v in z['grid'].shape]
    res = float(z['res'][0])
    origin = [float(v) for v in z['origin']]
    bad = []
    if [int(v) for v in cfg.get('shape', shape)] != shape:
        bad.append(f'shape yaml={cfg.get("shape")} npz={shape}')
    if abs(float(cfg.get('resolution', res)) - res) > 1e-9:
        bad.append(f'resolution yaml={cfg.get("resolution")} npz={res:g}')
    if max(abs(float(a) - b) for a, b in zip(cfg.get('origin', origin), origin)) > 1e-6:
        bad.append(f'origin yaml={cfg.get("origin")} npz={[round(v, 3) for v in origin]}')
    if bad:
        raise ValueError(f'地图 {path} 的 yaml 与 npz 不一致(文件损坏?): ' + '; '.join(bad))


def _pack3(xyz):
    xyz = np.asarray(xyz, np.int64)
    return (xyz[..., 0] << 42) | (xyz[..., 1] << 21) | xyz[..., 2]


def _octomap_encode(leaf_idx, res, free_idx=None):
    """占据叶索引 (N,3) -> .bt 数据段。free_idx 给了就一起写"已知自由"(10)叶。

    每个节点写 2 字节位掩码(每子 2 bit): 00=无, 01=占据叶, 10=空闲叶, 11=递归继续。
    只写占据 -> 文件里只有"占据/未知"; 同时给 free_idx 才是完整的三态占用体积
    (占据/自由/未知), 也就是教科书里那种 OctoMap。返回 (data, size, info)。
    """
    leaf = np.unique(np.asarray(leaf_idx, np.int64), axis=0)
    free_leaf = np.zeros((0, 3), np.int64) if free_idx is None else \
        np.unique(np.asarray(free_idx, np.int64), axis=0)
    if len(free_leaf):
        fp = _pack3(free_leaf)
        fp = fp[~np.isin(fp, _pack3(leaf))]           # 一个格子不能既占据又自由
        free_leaf = np.stack([fp >> 42, (fp >> 21) & ((1 << 21) - 1), fp & ((1 << 21) - 1)], 1)
    # ★ 关键: "有没有孩子"必须按**全部已知格(占据 ∪ 自由)**算。只按占据算的话,
    #   纯自由的那一片的祖先节点不在集合里, DFS 根本下不去, 自由空间就整片丢失
    #   (实测: 造一块自由空间, 写出来的文件里自由叶=0)。
    keys = np.vstack([leaf, free_leaf]) if len(free_leaf) else leaf
    occ1 = np.concatenate([np.ones(len(leaf)), np.zeros(len(free_leaf))]).astype(np.int64)
    fre1 = np.concatenate([np.zeros(len(leaf)), np.ones(len(free_leaf))]).astype(np.int64)
    nodes = {OCTOMAP_DEPTH: set(_pack3(keys).tolist())}
    full = {OCTOMAP_DEPTH: set(_pack3(leaf).tolist())}         # 16 层: 每个占据叶自身就是满块
    free_full = {OCTOMAP_DEPTH: set(_pack3(free_leaf).tolist()) if len(free_leaf) else set()}
    # 逐层往上是"计数"上传: 上一层的叶数 = 本层各子块的叶数之和(不是"有几个子块"),
    # 早先写成数子块个数, 于是整块全占据也认不出来, 导出的树几乎没剪枝。
    for level in range(OCTOMAP_DEPTH - 1, -1, -1):
        par, inv = np.unique(keys >> 1, axis=0, return_inverse=True)
        inv = np.ravel(inv)
        ocnt = np.bincount(inv, weights=occ1, minlength=len(par)).astype(np.int64)
        fcnt = np.bincount(inv, weights=fre1, minlength=len(par)).astype(np.int64)
        tot = 1 << (3 * (OCTOMAP_DEPTH - level))
        nodes[level] = set(_pack3(par).tolist())
        full[level] = set(_pack3(par[ocnt >= tot]).tolist())
        free_full[level] = set(_pack3(par[fcnt >= tot]).tolist())
        keys, occ1, fre1 = par, ocnt, fcnt
    buf = bytearray()
    stack = [(0, 0, 0, 0)]
    n_nodes = n_leaves = n_free = 0
    while stack:
        level, x, y, z = stack.pop()
        n_nodes += 1
        c14 = c58 = 0
        kids = []
        for i in range(8):
            # octomap 的子节点序号: bit0=x, bit1=y, bit2=z (OcTreeKey::computeChildIdx)
            cx, cy, cz = (x << 1) | (i & 1), (y << 1) | ((i >> 1) & 1), (z << 1) | ((i >> 2) & 1)
            key = (cx << 42) | (cy << 21) | cz
            if key in full[level + 1]:
                b = 2                              # 01 = 整个立方体都占据 -> 一个叶节点
                n_leaves += 1
            elif key in free_full[level + 1]:
                b = 1                              # 10 = 整个立方体都是已知自由
                n_free += 1
            elif key in nodes[level + 1]:
                b = 3                              # 11 = 还有孩子, 继续递归
                kids.append((cx, cy, cz))
            else:
                b = 0
            if i < 4:
                c14 |= b << (2 * i)
            else:
                c58 |= b << (2 * (i - 4))
        buf += bytes((c14, c58))
        for k in reversed(kids):
            stack.append((level + 1, k[0], k[1], k[2]))
    # octomap 的 size() 数的是"树的节点总数": 显式写出的节点 + 位掩码里的叶节点
    return bytes(buf), n_nodes + n_leaves + n_free, dict(
        nodes=n_nodes, leaf_nodes=n_leaves, free_leaf_nodes=n_free, res=float(res))


def read_octomap_bt(path, res=None, max_cells=60000000, pad=0.0):
    """读标准 OctoMap 二进制 OcTree(.bt) -> (grid, res, origin, info)。

    只解析占据叶(01), 空闲叶(10)忽略(当未观测)。res 缺省用文件分辨率, 给更粗的值可以降内存。
    """
    path = os.path.expanduser(path)
    with open(path, 'rb') as f:
        head = {}
        while True:
            raw = f.readline()
            if not raw:
                raise ValueError('不是 OctoMap .bt 文件(没有 data 行)')
            line = raw.decode('ascii', 'replace').strip()
            if not line or line.startswith('#'):
                continue
            k, _, v = line.partition(' ')
            if k.strip() == 'data':
                break
            head[k.strip()] = v.strip()
        data = f.read()
    if head.get('id', 'OcTree') != 'OcTree':
        raise ValueError(f'只支持 id OcTree(标准占据树), 这个文件是 {head.get("id")!r}')
    tree_res = float(head['res'])
    occupied, n_free = [], 0
    stack, pos = [(0, 0, 0, 0)], 0
    while stack:
        level, x, y, z = stack.pop()
        if pos + 2 > len(data):
            raise ValueError('OctoMap 数据段不完整')
        c14, c58 = data[pos], data[pos + 1]
        pos += 2
        kids = []
        for i in range(8):
            b = (c14 >> (2 * i)) & 3 if i < 4 else (c58 >> (2 * (i - 4))) & 3
            if b == 0:
                continue
            cx, cy, cz = (x << 1) | (i & 1), (y << 1) | ((i >> 1) & 1), (z << 1) | ((i >> 2) & 1)
            if b == 3:
                kids.append((cx, cy, cz))
            elif b == 2:
                occupied.append((level + 1, cx, cy, cz))
            else:
                n_free += 1
        if level + 1 > OCTOMAP_DEPTH:
            raise ValueError('树深超过 16, 不是标准 OctoMap OcTree')
        for k in reversed(kids):
            stack.append((level + 1, k[0], k[1], k[2]))
    if not occupied:
        raise ValueError('OctoMap 里没有占据体素')
    occ = np.asarray(occupied, np.int64)
    res_out = float(res or tree_res)
    side = (np.int64(1) << (OCTOMAP_DEPTH - occ[:, 0]))[:, None]
    lo = occ[:, 1:4] * side                                  # 叶格索引(0..65535)
    hi = lo + side
    wlo = (lo - OCTOMAP_MAX_VAL) * tree_res
    whi = (hi - OCTOMAP_MAX_VAL) * tree_res
    origin = np.floor((wlo.min(0) - pad) / res_out) * res_out
    shape = (np.ceil((whi.max(0) + pad - origin) / res_out).astype(np.int64) + 1)
    if int(np.prod(shape)) > max_cells:
        raise ValueError(f'OctoMap 展开后 {int(np.prod(shape)) / 1e6:.0f}M 格 > 上限 '
                         f'{max_cells / 1e6:.0f}M, 用 res 参数给更粗的输出分辨率')
    # 浮点容差: 体素边界正好落在格线上时 (2.1-2.0)/0.1 = 1.0000000000000009, 直接 ceil 会多占一格
    a = np.clip(np.floor((wlo - origin) / res_out + 1e-6).astype(np.int64), 0, shape)
    b = np.clip(np.ceil((whi - origin) / res_out - 1e-6).astype(np.int64), 0, shape)
    b = np.maximum(b, a + 1)
    grid = np.zeros(tuple(int(v) for v in shape), np.uint8)
    simple = ((b - a) == 1).all(axis=1)                       # 单位体素叶(常见情况)一次写完
    grid[a[simple, 0], a[simple, 1], a[simple, 2]] = OCC
    for k in np.nonzero(~simple)[0]:
        grid[a[k, 0]:b[k, 0], a[k, 1]:b[k, 1], a[k, 2]:b[k, 2]] = OCC
    info = dict(source_octomap=os.path.basename(path), octomap_res=tree_res,
                octomap_size=int(head.get('size', 0)), occupied_leaves=int(len(occ)),
                free_leaves=int(n_free), max_leaf_level=int(occ[:, 0].max()),
                out_res=res_out)
    return grid, res_out, origin, info


def _floor_points(cfg, rows, cols, h_px, floor_z=None, plane=None, level=None, flip_y=False):
    """2D 图的 (行,列) -> 3D 点。给了 plane 就按 z=a x+b y+c 取地面高度; 给了 level 再整体找平。"""
    x, y = _pixels_to_xy(cfg, rows, cols, h_px, flip_y=flip_y)
    z = np.full_like(x, float(floor_z or 0.0)) if plane is None else \
        plane[0] * x + plane[1] * y + plane[2]
    if level is not None:
        p = np.column_stack([x, y, z, np.ones_like(x)]) @ np.asarray(level).T
        x, y, z = p[:, 0], p[:, 1], p[:, 2]
    return x, y, z


def paint_floor_from_map(vmap, map_yaml, floor_z=None, thickness=0.3, free_thresh=None,
                         plane=None, level=None, keep_xy=None, flip_y=False):
    """用同源的 2D 占据图给稀疏点云补一层连续地板(白=可走)。

    FAST-LIO 的 PCD 常常只有墙和物体、地板很稀, 3D 规划的"地面支撑"会断;
    2D 图本来就是 pcd_to_map 从同一张 PCD 投出来的, 坐标天然对齐, 拿来当地板最省事。
    keep_xy: 可选的 (nx,ny) bool, 只在这些列上铺地板 —— 用来把可走范围限制在
    "点云真看过"的区域, 免得把整张 2D 图的白区都当成能走(实测见过 7 倍差)。
    返回铺了多少个格。
    """
    import cv2
    cfg = yaml.safe_load(open(os.path.expanduser(map_yaml)))
    pgm = os.path.join(os.path.dirname(os.path.abspath(os.path.expanduser(map_yaml))), cfg['image'])
    img = cv2.imread(pgm, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise ValueError(f'读不到 2D 图: {pgm}')
    h, w = img.shape
    ft = float(free_thresh if free_thresh is not None else cfg.get('free_thresh', 0.196))
    free = img > 255 * (1.0 - ft)
    if int(cfg.get('negate', 0)):
        free = ~free
    rows, cols = np.nonzero(free)
    x, y, z = _floor_points(cfg, rows, cols, h, floor_z=floor_z, plane=plane, level=level,
                            flip_y=flip_y)
    base = z - thickness
    i = np.floor((x - vmap.origin[0]) / vmap.res).astype(int)
    j = np.floor((y - vmap.origin[1]) / vmap.res).astype(int)
    k_lo = np.floor((base - vmap.origin[2]) / vmap.res).astype(int)
    k_hi = np.floor((z - vmap.origin[2]) / vmap.res).astype(int) + 1
    ok = (i >= 0) & (i < vmap.shape[0]) & (j >= 0) & (j < vmap.shape[1])
    if keep_xy is not None:
        ii, jj = np.clip(i, 0, vmap.shape[0] - 1), np.clip(j, 0, vmap.shape[1] - 1)
        ok &= keep_xy[ii, jj]
    i, j, k_lo, k_hi = i[ok], j[ok], np.maximum(k_lo[ok], 0), np.minimum(k_hi[ok], vmap.shape[2])
    n = 0
    for dz in range(int(max(1, (k_hi - k_lo).max()))):        # 逐层刷, 每层一次向量化写入
        sel = (k_lo + dz) < k_hi
        if not sel.any():
            break
        vmap.grid[i[sel], j[sel], k_lo[sel] + dz] = OCC
        n += int(sel.sum())
    return n


def observed_xy_mask(vmap, pts, radius=1.5):
    """点云在 xy 平面上覆盖到的列(再按 radius 膨胀) -> (nx,ny) bool。

    "看过"= 这一列上有任意高度的点。用它当地板填充的边界, 机器人就只在观测过的
    区域里走 —— 大厂房里 2D 图常常把"没扫到的地方"也画成可走(实测 7 倍差), 这是保险丝。
    """
    from scipy import ndimage
    m = np.zeros(vmap.shape[:2], bool)
    idx = vmap.world_to_idx(np.asarray(pts, float))
    ok = np.all((idx[:, :2] >= 0) & (idx[:, :2] < np.array(vmap.shape[:2])), axis=1)
    idx = idx[ok]
    m[idx[:, 0], idx[:, 1]] = True
    r = int(np.ceil(radius / vmap.res))
    if r > 0:                                   # 膨胀: 让相邻扫描条带之间能连起来
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        m = ndimage.binary_dilation(m, (xx * xx + yy * yy) <= r * r)
    return m


def _map_2d_masks(map_yaml, free_thresh=None, occupied_thresh=None, flip_y=False):
    """读 2D 占据图, 返回 (cfg, free, occ) —— free/occ 都是 (H,W) 布尔(图像行序)。"""
    import cv2
    cfg = yaml.safe_load(open(os.path.expanduser(map_yaml)))
    pgm = os.path.join(os.path.dirname(os.path.abspath(os.path.expanduser(map_yaml))), cfg['image'])
    img = cv2.imread(pgm, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise ValueError(f'读不到 2D 图: {pgm}')
    ft = float(free_thresh if free_thresh is not None else cfg.get('free_thresh', 0.196))
    ot = float(occupied_thresh if occupied_thresh is not None else cfg.get('occupied_thresh', 0.65))
    free = img > 255 * (1.0 - ft)
    occ = img < 255 * (1.0 - ot)
    if int(cfg.get('negate', 0)):
        free, occ = ~free, ~occ
    cfg['_flip_y'] = int(bool(flip_y))
    return cfg, free, occ


def _pixels_to_xy(cfg, rows, cols, h_px, flip_y=False):
    """2D 图的 (行,列) -> 世界 (x,y)。

    ROS 标准约定: 图像第 0 行 = 地图最上方 = 最大 y(所以用 h_px-1-row)。
    **但自己写的 pcd->pgm 脚本常常是"行 0 = 最小 y"** —— 实测 ws_slam 的 map1.pgm
    按标准读只有 8% 的黑格能对上点云切片, 翻转后 96%, 所以这里带一个开关。
    """
    res = float(cfg['resolution'])
    x = float(cfg['origin'][0]) + (cols + 0.5) * res
    if flip_y:
        y = float(cfg['origin'][1]) + (rows + 0.5) * res
    else:
        y = float(cfg['origin'][1]) + (h_px - 1 - rows + 0.5) * res
    return x, y


def detect_map2d_y_flip(map_yaml, pts, z_band=(-1.05, 0.5)):
    """自动判 2D 图的 y 方向: 拿"生成这张 2D 图用的那层点云切片"去对它的黑格。

    返回 (flip, 分数 dict)。flip=True 表示这张图是"行 0 = 最小 y"(非 ROS 标准)。
    """
    import cv2
    cfg = yaml.safe_load(open(os.path.expanduser(map_yaml)))
    pgm = os.path.join(os.path.dirname(os.path.abspath(os.path.expanduser(map_yaml))),
                       cfg['image'])
    img = cv2.imread(pgm, cv2.IMREAD_GRAYSCALE)
    h_px, w_px = img.shape
    res = float(cfg['resolution'])
    black = img < 255 * (1.0 - float(cfg.get('occupied_thresh', 0.65)))
    pts = np.asarray(pts, float)
    band = pts[(pts[:, 2] > z_band[0]) & (pts[:, 2] < z_band[1])][:, :2]
    if len(band) == 0:
        return False, dict(note='切片带里没有点, 用默认(标准 ROS)', flip=False)
    col = np.floor((band[:, 0] - float(cfg['origin'][0])) / res).astype(int)
    row_y = np.floor((band[:, 1] - float(cfg['origin'][1])) / res).astype(int)
    out = {}
    for name, row in (('standard', h_px - 1 - row_y), ('flipped', row_y)):
        ok = (col >= 0) & (col < w_px) & (row >= 0) & (row < h_px)
        hit = np.zeros((h_px, w_px), bool)
        hit[row[ok], col[ok]] = True
        dil = cv2.dilate(hit.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        out[name] = round(float((black & dil).sum() / max(1, black.sum())), 3)
    out['flip'] = bool(out['flipped'] > out['standard'] + 0.15)
    return out['flip'], out


def paint_walls_from_map(vmap, map_yaml, floor_z=None, wall_height=2.0, plane=None, level=None,
                         flip_y=False):
    """把 2D 图里的占据格立成墙(从 floor_z 到 floor_z+wall_height), 用来把纯 2D 图变成 2.5D 体素图。"""
    cfg, _, occ = _map_2d_masks(map_yaml, flip_y=flip_y)
    rows, cols = np.nonzero(occ)
    x, y, z = _floor_points(cfg, rows, cols, occ.shape[0], floor_z=floor_z, plane=plane,
                            level=level, flip_y=flip_y)
    i = np.floor((x - vmap.origin[0]) / vmap.res).astype(int)
    j = np.floor((y - vmap.origin[1]) / vmap.res).astype(int)
    k_lo = np.floor((z - vmap.origin[2]) / vmap.res).astype(int)
    k_hi = np.ceil((z + wall_height - vmap.origin[2]) / vmap.res).astype(int)
    ok = (i >= 0) & (i < vmap.shape[0]) & (j >= 0) & (j < vmap.shape[1])
    i, j, k_lo, k_hi = i[ok], j[ok], np.maximum(k_lo[ok], 0), np.minimum(k_hi[ok], vmap.shape[2])
    n = 0
    for dz in range(int(max(1, (k_hi - k_lo).max()))):
        sel = (k_lo + dz) < k_hi
        if not sel.any():
            break
        vmap.grid[i[sel], j[sel], k_lo[sel] + dz] = OCC
        n += int(sel.sum())
    return n


def voxelmap_from_2d(map_yaml, res=0.25, floor_z=0.0, wall_height=2.0,
                     floor_thickness=0.3, z_margin=0.4, frame_id='map', flip_y=False):
    """纯 2D 占据图 -> 2.5D 体素图(地板 + 竖直墙)。没有三维信息, 但能直接跑 3D 规划。"""
    cfg, free, occ = _map_2d_masks(map_yaml, flip_y=flip_y)
    h_px, w_px = free.shape
    m_per_px = float(cfg['resolution'])
    nx = int(np.ceil(w_px * m_per_px / res))
    ny = int(np.ceil(h_px * m_per_px / res))
    nz = int(np.ceil((floor_thickness + z_margin + wall_height + z_margin) / res)) + 1
    origin = np.array([float(cfg['origin'][0]), float(cfg['origin'][1]),
                       floor_z - floor_thickness - z_margin])
    vm = VoxelMap(np.zeros((nx, ny, nz), np.uint8), res, origin, frame_id)
    n_f = paint_floor_from_map(vm, map_yaml, floor_z, floor_thickness, flip_y=flip_y)
    n_w = paint_walls_from_map(vm, map_yaml, floor_z, wall_height, flip_y=flip_y)
    vm.meta.update(source_2d_map=os.path.basename(map_yaml), free_cells=int(free.sum()),
                   occupied_cells=int(occ.sum()), floor_voxels=n_f, wall_voxels=n_w)
    return vm


def free_mask_from_map(vmap, map_yaml, floor_z, height=2.0, free_thresh=None,
                       plane=None, level=None, flip_y=False):
    """同源 2D 图里"可走"的区域 × [floor_z, floor_z+height] -> "已知自由"空间 mask。

    用途: 导出**三态** OctoMap(占据/自由/未知)。本包不做 ray casting(只存占据),
    所以"自由"这件事得从外部信息来 —— 最现成的就是同一张 2D 图(它本来就标了哪里能走),
    再按"机器人身高那一段高度是空的"给一层体积。返回 bool 数组(和 vmap.grid 同形状)。
    """
    cfg, free, _ = _map_2d_masks(map_yaml, free_thresh=free_thresh, flip_y=flip_y)
    rows, cols = np.nonzero(free)
    x, y, z = _floor_points(cfg, rows, cols, free.shape[0], floor_z=floor_z,
                            plane=plane, level=level, flip_y=flip_y)
    m = np.zeros(vmap.shape, bool)
    i = np.floor((x - vmap.origin[0]) / vmap.res).astype(int)
    j = np.floor((y - vmap.origin[1]) / vmap.res).astype(int)
    k_lo = np.floor((z - vmap.origin[2]) / vmap.res).astype(int)
    k_hi = np.floor((z + height - vmap.origin[2]) / vmap.res).astype(int) + 1
    ok = (i >= 0) & (i < vmap.shape[0]) & (j >= 0) & (j < vmap.shape[1])
    i, j, k_lo, k_hi = i[ok], j[ok], np.maximum(k_lo[ok], 0), np.minimum(k_hi[ok], vmap.shape[2])
    n = 0
    for dz in range(int(max(1, (k_hi - k_lo).max()))):
        sel = (k_lo + dz) < k_hi
        if not sel.any():
            break
        m[i[sel], j[sel], k_lo[sel] + dz] = True
        n += int(sel.sum())
    return m, n
