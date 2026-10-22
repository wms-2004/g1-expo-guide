# HANDOFF —— 宇树 G1 三维导航(`g1_nav3d`)工作交接

当前控制器已于 2026-10-17 改为完整路径 Pure Pursuit + 受阻时局部绕行接回。
同日后续默认改为整条多航点任务：一次规划整任务，位置0.6m与保存箭头朝向±10°同时满足一次即确认到站，零速停留5秒再去下一点；停留期间不反复纠正或重启计时，不加角速度/站稳门槛，音频不播，最终保持停车。
以当前 README 开头和 config/nav3d_g1.yaml 为准；本文下方 2026-10-07 的滚动窗口、
周期全局重算及旧终点控制说明是历史记录。

> 交接人: 上一轮做这个包的助手(以下称"我")
> 接手人: 你 —— 负责把这套东西**在真机上跑通**的人
> 日期: 2026-10-07
> 本文目的: 让你**不需要再问我**, 就能接手继续干。所有命令都能直接复制运行。

---

## 0. 一分钟速览

| 问题 | 答案 |
|---|---|
| 交付的是什么 | **原工作空间 + 把 2D 导航换成 3D 导航**: `~/桌面/导航/nav_ws_src_3dnav.tar.gz`(523 MB) |
| 新导航在哪 | 工作空间里的**新包** `src/g1_nav3d/`(独立包, 也单独打了个 `g1_nav3d_src.tar.gz`) |
| 导航入口 | `ros2 launch g1_nav navigation.launch.py map:=<3D格栅图>.yaml rviz:=true`(原来的 2D 入口备份成 `navigation_2d.launch.py.bak`) |
| 定位/建图/匹配 | **一个字节没动**(有 `src/verify_untouched.sh` 一键证明) |
| 现在状态 | 离线全部验证完(测试/真图规划/闭环仿真/动态障碍/速度链); **没上过真机** |
| 你第一步干什么 | 在机器人上编译 → 起定位 → **核对 TF 的 z 与地面关系** → `cmd_vel_preview` 空跑(见第 12 节) |
| 最大风险 | ① 实机尺寸/步高没标定 ② TF 与地图坐标系一致性 ③ 真实点云下的动态障碍没测 |

---

## 1. 背景与硬约束(先读这个, 别越界)

**任务**: 给宇树 G1 人形机器人做**三维导航** —— 3D 格栅地图 + 能越障的路径规划 + 路径跟踪。
参考实现是"机器人工匠阿杰"的 `jie_3d_nav`(给机器狗, ROS 2 Humble, 仓库: <https://gitee.com/s-robot/jie_3d_nav>)。

**用户(你现在的同事)定的红线**:

1. **定位 / 建图 / 匹配 绝对不能改** —— 他们用 FAST_LIO + 双重 ICP 配准, 已上真机验证过。
   涉及的原包: `FAST_LIO`、`FAST_LIO_LOCALIZATION`、`lidar_pkg`, 以及 `g1_nav` 里的
   `nav_adapter`(定位接口)、`velocity_gate`(失效停车闸门)、`pcd_to_map`。
2. **只允许改导航** —— 原来的 2D 导航(`map_server + planner_server(NavFn) + controller_server(MPPI)
   + smoother + behavior_server + bt_navigator`)整层换成 3D。
3. 速度出口必须仍然走原来的安全链: `/nav/cmd_vel_raw → velocity_smoother → velocity_gate → /cmd_vel → G1 SDK`。

---

## 2. 交付物清单(哪个是哪个)

| 文件 / 目录 | 是什么 | 用途 |
|---|---|---|
| ⭐ `~/桌面/导航/nav_ws_src_3dnav.tar.gz` (523 MB) | **原工作空间 + 3D 导航** | **上机用这个** |
| `~/nav_ws3d/` | 上面那个的**已解压版** | 直接看/编/改 |
| `~/桌面/导航/g1_nav3d_src.tar.gz` (888 KB) | **独立 3D 导航包**(只有导航) | 单独看导航代码 / 放进别的工程 |
| `~/g1_nav_ws/src/g1_nav3d/` | 我开发时的工作副本(内容同上) | 我在这改的, 与 tar 内容一致 |
| `~/桌面/导航/nav_ws_src.tar.gz` (522 MB) | **你同事给的原始包, 只读、未动** | 对比/回退 |
| `~/maps/` | 我做的 3D 地图数据(不是包) | 测试用; 上机要按自己场地重建 |
| `~/桌面/导航/g1_nav3d_demo/` | 所有出图/GIF/截图 | 报告/演示素材 |

**交付工作空间结构**(解压 `nav_ws_src_3dnav.tar.gz` 之后):

```
nav_ws3d/
├── HANDOFF.md                  ← 本文
├── README_3D导航.md             ← 简明版(改了什么/怎么用/怎么回退)
└── src/
    ├── FAST_LIO/                ← 原样 ✓
    ├── FAST_LIO_LOCALIZATION/   ← 原样 ✓
    ├── lidar_pkg/               ← 原样 ✓
    ├── g1_nav/                  ← 原样, 只换了导航入口
    │   ├── launch/navigation.launch.py         ← **新的 3D 入口**
    │   ├── launch/navigation_2d.launch.py.bak  ← 原 2D 入口(备份)
    │   └── (其余全部原样: g1_nav/*.py, scripts/*, config/nav2.yaml, behavior_trees/, rviz/)
    ├── g1_nav3d/                ← **新增的 3D 导航包**(下面第 5/16 节详细讲)
    └── verify_untouched.sh      ← 证明"定位建图匹配没被动过"
```

**验证没动过**(随时可跑):

```bash
~/nav_ws3d/src/verify_untouched.sh
# 期望输出:
#   FAST_LIO: 一致 ✓   FAST_LIO_LOCALIZATION: 一致 ✓   lidar_pkg: 一致 ✓
#   g1_nav: 只有 launch/navigation.launch.py 不同 + 多一个 navigation_2d.launch.py.bak
```

---

## 3. 系统总览

### 3.1 数据流

```
【定位/建图/匹配 —— 原包, 不许动】
  Livox 雷达 ──▶ FAST_LIO(里程计) ──▶ FAST_LIO_LOCALIZATION(双重 ICP 重定位) ──▶ TF map→camera_init
                    │                                   │
                    └── /cloud_registered ──────────────┘
                                │
                    nav_adapter(原包) ──▶ /nav/odom、/nav/obstacles(机体高度带点云)、TF map→nav_base
                                │
                                ▼
【导航 —— 新包 g1_nav3d】
  nav3d_planner   : 3D 格栅地图 + TF 位姿 + 动态障碍 + 任务约束 ──▶ /nav3d/plan(3D 路径)
  nav3d_controller: 跟随 /nav3d/plan ──▶ /nav/cmd_vel_raw
                                │
                                ▼
【安全链 —— 原包, 不许动】
  /nav/cmd_vel_raw ─▶ velocity_smoother(nav2, 原参数) ─▶ velocity_gate(失效停车) ─▶ /cmd_vel ─▶ G1 SDK
```

### 3.2 谁负责什么(边界表)

| 层 | 原 2D 方案 | 现在(3D) | 是否我写的 |
|---|---|---|---|
| 地图 | `nav2_map_server` 读 2D 栅格 | `nav3d_planner` 读 **3D 格栅(.yaml/.npz)或 OctoMap(.bt)** | ✅ 我写的 |
| 全局规划 | `planner_server`(NavFn, 2D costmap) | `nav3d_planner`(3D 26 邻域搜索) | ✅ |
| 路径平滑 | `smoother_server` | 内置(`simplify+smooth`, 带可通行检查) | ✅ |
| 局部控制 | `controller_server`(**MPPI**, 采样式) | `nav3d_controller`(纯跟踪 + 台阶减速 + 安全层) | ✅ |
| 行为/恢复 | `behavior_server` + `bt_navigator`(行为树) | 内置(到点转正 / 停等 / 任务链必经点); **无行为树** | ✅ |
| 定位接口 | `nav_adapter` | **原样**(同参数) | ❌ 原包 |
| 速度平滑/闸门 | `velocity_smoother`/`velocity_gate` | **原样**(同参数同话题) | ❌ 原包 |
| 速度出口 | `/nav/cmd_vel_raw → smoothed → /cmd_vel` | **完全相同** | ❌ 原包 |

### 3.3 我的包只通过 4 个接口挂到你的系统上

都在 `src/g1_nav3d/config/nav3d_g1.yaml` 的 `topics:` 段:

```yaml
map_frame: map                 # 从 TF 拿位姿 map→nav_base
base_frame: nav_base
local_cloud_topic: /cloud_registered   # 动态障碍(可选)
cmd_vel_topic: /nav/cmd_vel_raw        # 交给你的安全链
goal_topic: /goal_pose ; plan_topic: /nav3d/plan ; marker_topic: /nav3d/markers
```

换定位源(比如以后上 Odin1)、换机器人, 只改这几行; 规划/控制/地图代码不动。

---

## 4. 我是怎么做的(工作过程 + 技术路线 + 参考)

### 4.1 参考了什么(阿杰 `jie_3d_nav`)

我把阿杰的仓库拉下来**逐文件读过**(`/tmp/jie3d2`, 需要时自己 `git clone https://gitee.com/s-robot/jie_3d_nav`),
他的技术路径是:

| 层 | 阿杰的实现(源码位置) | 说明 |
|---|---|---|
| PCD → OctoMap | `jie_octomap/src/pcd_to_octomap_node.cpp` | Open3D 读 PCD → OctoMap |
| 3D 路径规划 | `octo_planner/src/jie_path_node.cpp`(1205 行) | **26 邻域 A\*** (`make26Directions`、`std::priority_queue`、欧氏启发), 三层栅格 `occupied / preblocked / traversable` + `preblocked_costmap`(半径 3 格、权重 1.5) |
| 控制器 | `octo_planner/src/d1_controller.cpp`(911 行) | **前视点 + 横向误差反馈 + 横移**(`lookahead_distance 0.20`、`lateral_gain 1.5`、`enable_lateral_motion true`、`linear.y`) |
| 可视化/工具 | `jie_octomap/*` (Qt/VTK GUI、Web 页面 rosbridge+three.js) | 查看/编辑 OctoMap |

**我沿用了他什么**: 三层栅格结构(`occupied → preblocked → traversable` + 风险代价带)、`hasGroundSupport`
那套地面支撑判据、26 邻域图搜索、外部注入禁行层(`external_preblocked`)、
以及他文档里那六项功能(PCD→OctoMap、2D 图→3D、`.world/.sdf`→3D、地图包存取、栅格查看与编辑、网页选点规划)。

**我改了他什么(为什么不能照搬)** —— 因为他是**机器狗**, 我们是**人形 G1**:

| 项 | 阿杰(狗) | 我(G1) | 原因 |
|---|---|---|---|
| 机体模型 | 半径 0.20 的**球** | **分段圆柱** `(0.10,0.35,r0.12) 小腿 / (0.35,1.05,r0.32) 躯干手臂 / (1.05,1.35,r0.25) 头肩` | 人型高 1.35 m 上半身宽: 既要保证 1.35 m 净空(1 m 矮空间直接禁行), 又不能因为腿粗迈不过 10 cm 坎 |
| 脚部 | 从地面算起 | 加 `foot_clearance 0.10`(脚下 10 cm 以下不挡靠近) | "越障"的来源: 10 cm 坎能踩上去, 60 cm 墙仍然过不去 |
| 台阶能力 | 隐式 1 格 | 显式 `step_up 0.15 / step_down 0.20` + `step_reach 0.50`(迈步够得着) | 狗的狗腿可以大步跨, G1 步高有限, 且必须能配实机实测值 |
| 邻居规则 | 直接 26 邻域 | **平地只走 8 邻域; 只有 dz≠0 才允许迈到 `step_reach`** | 平地长距离"跳"会跨过窄缝/窄障碍(中间格没检查) |
| 边缘安全 | 无 | `edge_margin 0.18`(落脚点周围有超能力落差就否决) | 真机上"贴着楼梯沿走"= 踩空摔下去(实测路径从贴沿 0.05 m 变成 0.25 m) |
| 代价 | 风险带 | 风险带 + **落差代价 `edge_*` + 净空代价 `clear_*`** | 让路径在楼梯/走廊**走中间**而不是贴边(必须逐层做 2D 距离变换, 用 3D 距离会被上下层稀释) |
| 横移 | 有(`linear.y`) | **无**(G1 不给横移) | G1 用 SDK 步态, 横移交给步态层; 我们改成"转向 + 前进" |
| 地图格式 | OctoMap(.bt) + Open3D + Qt/VTK | **自己的 3D 格栅(.npz/.yaml)为内部格式, `.bt` 双向互转** | 免掉 Open3D/Qt/VTK 这些在 Jetson 上装不上的依赖; 规划直接 numpy 索引, 单次 0.4~1.2 s |
| 搜索实现 | C++ `std::priority_queue` A* | SciPy 稀疏图 Dijkstra(同一族, 图/代价一样) | 代码短、C 速度、1 Hz 重规划够用 |
| 控制 | 前视点 + 横向增益 | 纯跟踪 + **台阶减速** + **三档安全层** + 立即重规划 | 人型越障要减速迈步; 前方有人要"停下等" |

### 4.2 为什么不用 nav2 那套 2D 栈(用你们自己的参数说明)

你们原来的 `config/nav2.yaml` 是这么配的:

```yaml
planner_server:  nav2_navfn_planner/NavfnPlanner (use_astar: true)   # 2D A*
controller_server: nav2_mppi_controller::MPPIController             # 采样式局部控制(不是 DWA/DWB)
local_costmap:   obstacle_layer(min/max_obstacle_height: -10/+10)   # 收到的是 nav_adapter 过滤后的点云
footprint: [[0.30,0.30],[0.30,-0.30],[-0.30,-0.30],[-0.30,0.30]] + padding 0.05, inflation 0.35
```

注意: **不是 DWA/DWB, 是 MPPI**(MPPI/DWA 都是"2D 代价图上采样速度"), 它没法表达
"这个 15 cm 台阶能踩上去、那个 60 cm 墙不能翻" —— 因为规划只活在 x-y 平面。
另外 `nav_adapter` 已经把点云按 IMU 高度带 `min_height -1.0 / max_height 0.5`(≈地面上 0.25~1.75 m)
过滤过一遍(这点比我最初以为的讲究), 但进了 costmap 之后高度信息还是被压成 2D。

所以我把这一层换成 3D: **地图是 3D 格栅, 代价里带高度/落差, 控制里带台阶减速**。

### 4.3 关键设计决策(为什么是现在这样)

| 决策 | 理由 |
|---|---|
| 内部地图用**均匀 3D 格栅**(0.2 m), 而不是直接拿 OctoMap 当内部格式 | 规划器要的是稠密栅格索引 + 稀疏图; OctoMap 的多分辨率叶节点要先展开才能跑 A*, 反而慢。对外仍提供**标准 `.bt` 双向互转**, 并且**`.bt` 可以直接当 `map_file`** |
| 全局搜索用 **Dijkstra**(SciPy) 而不是自己写 A* | 同一张图、同一套代价; SciPy 是 C 实现, 1 Hz 重规划够快; 想换 A* 只改 `_graph/plan_path` |
| 控制用**纯跟踪**而不是再加一层 DWA | 人形步态由 SDK 负责, 速度空间采样(DWA/MPPI)需要 2D costmap 且要跟步态耦合; 我们用"路径点都是安全落脚点 + 台阶减速 + 安全停走" |
| **不做 ray casting**(自由空间靠同源 2D 图) | 真正的 ray casting 需要每条扫描线的传感器位姿(在 bag 里, PCD 里没有); 详见第 9/15 节 |
| 加**滚动窗口(≤30 m)+ 回退阶梯** | 190 m 外目标 + 整图 ROI 会 6.5 s / 525 MB; 窗口收到 30 m 后 0.8 s。回退阶梯是为了"临时目标落在墙里"时不卡死(真图实测卡死过) |

---

## 5. 实现了哪些功能(逐项 + 对应文件/命令)

### 5.1 地图(建图侧工具)

| 功能 | 命令 | 备注 |
|---|---|---|
| PCD → 3D 格栅 | `tools/build_map.py 地图.pcd --out ~/maps/x --res 0.2` | 体素化占据格 |
| 同上 + 导出 OctoMap | 加 `--to-octomap ~/maps/x.bt` | 会顺手写同名 `.yaml`(存 meta/找平变换) |
| OctoMap → 3D 格栅 | `--from-octomap x.bt` | 也可直接把 `.bt` 当 `map_file` 给规划节点 |
| 2D 栅格图 → 2.5D 格栅 | `tools/build_map.py --from-2d-map map.yaml --out x` | 地板 + 竖墙 |
| PCD + 同源 2D 图补地板 | `--floor-from-map map.yaml --floor-z <原图地面z>` | 稀疏点云专用(FAST-LIO 图地板很稀) |
| 只铺"点云看过"的区域 | 加 `--floor-only-observed 3.0` | 防止 2D 图把可走面放大(实测 7 倍) |
| 2D 图 y 方向自动判别 | 默认 `--map2d-y auto` | 自己写的 pcd→pgm 脚本常常"行0=最小y"(实测 8% → 96%) |
| 整图找平 | `--level-map` | 拟合地面平面并旋转到水平, 变换存 meta |
| z 轴朝下的图翻转 | `--flip-z --floor-z <原图地面z>` | `z' = floor_z - z`, 让地面落到 0、上方向 = +z |
| Gazebo `.world/.sdf` → 3D 格栅 | `tools/import_world.py 场景.world --out x --floor-thickness 0.3` | 纯 XML+NumPy, 不需要装 Gazebo |
| 三态 OctoMap(占据/自由/未知) | 建图时加 `--to-octomap x.bt --octomap-free-height 2.2` | 写 `01` 占据叶 + `10` 自由叶 |
| 合成测试场景 / 200 m 赛道 | `tools/make_test_scenes.py` / `tools/make_course.py` | 12+2 个带真值场景 / 7 个障碍的赛道 |

### 5.2 规划(核心算法)

文件: `g1_nav3d/planner3d.py`(526 行)、`g1_nav3d/planner_node.py`(在线节点)

| 功能 | 说明 |
|---|---|
| 五层栅格 | `occupied → 地面支撑 → standable → preblocked → traversable → risk`(全向量化, OpenCV/SciPy) |
| 人型可通行判据 | 分段圆柱 + `step_up/step_down/foot_clearance/step_reach/edge_margin`(参数在第 7 节) |
| 邻居规则 | 平地 8 邻域; `dz≠0` 允许 `step_reach`(0.5 m)迈步 |
| 代价 | 长度 + `slope_cost·|dz|` + 风险带 + 落差代价 + 净空代价(走中间) |
| 路径后处理 | `simplify`(可通行检查)+ `smooth`(只往代价不升的方向抹平) |
| 在线滚动窗口 | 只规划前方 `max_plan_distance=30 m` |
| **回退阶梯** | 30 m →18→10.5→6 m 依次尝试, 保证"只要能挪动就有路径"; 记住上次成功的档位防抖动 |
| 目标 z 吸附 | `ground_z()`: 把位姿/目标的 z 吸附到**最近的脚下地面**(防定位 z 抖动把地面切掉) |
| 任务链 | `/nav3d/waypoints`(nav_msgs/Path, 每个 pose 一个必经点), 到点自动推进; `/nav3d/mission_status` 报进度 |
| 人工禁行/挖空 | `/nav3d/blocked_zones`、`/nav3d/free_zones`(锁存 MarkerArray, CUBE=一块区域); 同时订 volatile+锁存两种 QoS |
| 动态障碍 | `/cloud_registered` 体素化 + TTL(3 s)过期; 向量化去重 |
| 规划失败处理 | 发**空路径**清掉旧路径(RViz 不会显示"假路径"); `allow_partial_progress` 控制"目标不连通时要不要先走到能走的地方" |

### 5.3 控制(`g1_nav3d/controller_node.py`)

| 功能 | 说明/参数 |
|---|---|
| 纯跟踪 | 前视 `lookahead 0.60 m`; `wz = 1.5 × 航向误差`(±0.6 rad/s); 目标在侧后方 >1.2 rad 时原地转 |
| 台阶减速 | 沿弧长看前方 1.5 m 内的落差 `dz`, `scale = max(0.35, 1/(1+4dz))` |
| 局部安全层(三档) | 急停带 `0.55 m`(停) / 减速带 `1.2 m`(线性减速) / 障碍走开后 `resume_hold 0.5 s` 才恢复(滞环) |
| 立刻重规划 | 刚被挡住时发 `/nav3d/replan_request` 让规划器**马上**重算(不等 1 s 周期) |
| 障碍点云超时 | `obstacle_timeout 1.0 s`: 点云停发→报警并按"无障碍"处理(否则会永久卡死; 上游有 velocity_gate 兜底) |
| 路径超时停车 | `stale_plan_timeout 3.0 s`(**必须 ≥ 2×replan_period**, 否则"上一次还在算"就被判超时→走走停停) |
| 到点行为 | 到达 `/nav3d/goal`(真实目标, 不是滚动窗口末端)后原地对齐朝向再停 |
| 输出 | `Twist` 只发 `linear.x` + `angular.z`(不发 `linear.y`, G1 不横移) |

### 5.4 可视化与工具

| 功能 | 命令 | 看到什么 |
|---|---|---|
| **网页版**(选起终点→出路径) | `tools/web_viewer.py --map ~/maps/x.yaml --port 8088` → 浏览器开 <http://localhost:8088> | 3D 高度场(蓝低红高)、鼠标旋转/缩放、**单击设起点、再单击设终点→自动规划**、面板显示路径长度/耗时/可通行体素数; 点得不准会自动吸附到最近可走点 |
| 3D 格栅**方块**视图(RViz) | `tools/show_voxels.py --map X --center cx cy cz --size dx dy dz` + `rviz/voxel_view.rviz` | 红=占据体素方块、绿=可通行方块(0.2 m 一格, 留着缝) |
| OctoMap 点云视图(RViz) | `tools/publish_octomap.py --bt x.bt` + `rviz/octomap_view.rviz` | 红=占据叶、蓝=已知自由叶(三态) |
| 导航全程可视化(RViz) | `rviz/nav3d.rviz`(launch 自带 `rviz:=true`) | 地形网格、路径、起终点、禁行区、编辑点; 9 个预存视角 |
| 离线出图 | `tools/plan_preview.py --map X --out /tmp/p` | 俯视 PNG + 3D PNG + 行走 GIF |
| **窄道体检** | `tools/audit_clearance.py --map X --start x y z --goal x y z --out /tmp/a` | 余量场(绿宽/红紧)、全程最小余量、最紧的几处坐标、余量直方图 |
| **实机标定** | `tools/calibrate.py --show` / `--write ...` / `--verify` | 打印"量什么怎么量"; 写进配置(自动备份)并当场验证"该上的上得去、该拦的拦得住" |
| **地图编辑**(RViz 划禁行/擦噪声) | `ros2 run g1_nav3d nav3d_map_edit ...` + RViz `Publish Point`; 或 launch `edit:=true` | 点一下划一块; `/nav3d/edit_cmd` 切 `block/free/undo/clear/save/list`; 编辑存成 `<map>_edits.yaml` |
| **闭环仿真**(假机器人) | `tools/sim_loop.py --map X --start ... --goal ...` | 只跑规划+控制+TF 闭环, 出 PASS/FAIL 门限 + 轨迹 CSV + 报告 JSON; `--phantom "x y r t0 t1"` 会放一个"会动的假人"挡路测局部避障 |
| **bag 回放** | `tools/replay_bag.sh --bag <bag> --map X [--rate 1.0] [--no-rviz]` | 先检查 bag 里有没有 TF/点云, 再带 `use_sim_time` 起全套回放 |
| 200 m 赛道全程规划 | `tools/plan_full_course.py` | 三种跑法(paseline/必经点/两侧禁行)对比 + 剖面图 |

### 5.5 在线节点 · 话题表

| 话题 | 方向 | 类型 | 说明 |
|---|---|---|---|
| `/goal_pose` | 订阅 | PoseStamped | 目标点(RViz "2D Goal Pose" 或上层发) |
| `/nav3d/waypoints` | 订阅 | nav_msgs/Path | **任务链必经点**(每个 pose 一个点, 到点自动推进) |
| `/nav3d/blocked_zones` | 订阅 | MarkerArray(CUBE) | 人工禁行区 |
| `/nav3d/free_zones` | 订阅 | MarkerArray(CUBE) | 人工挖空区(擦点云噪声/幻影障碍) |
| `/cloud_registered` | 订阅 | PointCloud2 | 动态障碍(来自你的定位/建图) |
| `/nav/obstacles` | 订阅(控制器) | PointCloud2 | 机体坐标系障碍点(来自 nav_adapter), 局部安全层用 |
| `/nav3d/plan` | **发布** | nav_msgs/Path | 3D 路径(给控制器 + RViz) |
| `/nav3d/goal` | **发布** | PoseStamped(锁存) | 真实目标(滚动窗口下控制器用它判到点) |
| `/nav3d/markers` | **发布** | MarkerArray(锁存) | 地形/路径/起终点可视化 |
| `/nav3d/mission_status` | **发布** | String(锁存) | 任务链进度 |
| `/nav3d/replan_request` | **发布**(控制器) | Bool | "前方被挡, 立刻重算" |
| `/nav3d/edit_cmd` | 订阅(编辑节点) | String | `block/free/undo/clear/save/list` |
| `/clicked_point` | 订阅(编辑节点) | PointStamped | RViz Publish Point 的点 |
| `/nav/cmd_vel_raw` | **发布** | Twist | 速度 → 你的 smoother → gate → `/cmd_vel` |

---

## 6. 怎么用(可复制)

### 6.0 环境准备(每次开终端)

```bash
source /opt/ros/humble/setup.bash
source ~/nav_ws3d/install/setup.bash      # 编译后才有
```

⚠️ **跑任何 Python 工具都要用系统 python, 并且关掉用户 site-packages**:
```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/xxx.py ...
```
(这台笔记本上 conda 的 python 会抢 numpy/scipy; 机器人上同理, 用系统 python 最稳)

### 6.1 编译

```bash
cd ~/nav_ws3d
colcon build --symlink-install                       # 机器人上(有 unitree_sdk2)整编
# 笔记本上(缺 unitree_sdk2)只编导航链路:
colcon build --symlink-install --packages-up-to g1_nav g1_nav3d
```

### 6.2 离线流程(不动机器人)

```bash
cd ~/nav_ws3d/src/g1_nav3d

# ① 建图(模板: 工厂/大空间, z 朝下的图; 参数按自己场地调)
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/build_map.py 你的地图.pcd \
    --out ~/maps/site1 --res 0.2 \
    --flip-z --floor-z 1.0 \
    --level-map \
    --floor-from-map 同源2D图.yaml \
    --floor-only-observed 3.0 \
    --z-min -0.5 --z-max 3.0 \
    --to-octomap ~/maps/site1.bt --octomap-free-height 2.2
# 日志里会打: 2D 图 y 方向自动判定 / 找平残差 / 铺了多少地板格 / OctoMap 叶数

# ② 自测(改参数/换图后必跑)
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_planner3d.py
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_scenes3d.py
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_layers3d.py
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_io3d.py
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_tools3d.py
G1_NAV3D_TEST_MAP=~/maps/site1.yaml PYTHONNOUSERSITE=1 /usr/bin/python3 -m pytest test/test_ros_pipeline.py -s

# ③ 看图(网页可点选起终点)
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/web_viewer.py --map ~/maps/site1.yaml --port 8088
#   浏览器: http://localhost:8088   (单击=起点, 再单击=终点, 自动出路径)

# ④ 体检(窄道余量)
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/audit_clearance.py --map ~/maps/site1.yaml \
    --start <x> <y> 0.3 --goal <x> <y> 0.3 --out /tmp/audit

# ⑤ 闭环仿真(不动真机验证规划+控制)
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/sim_loop.py --map ~/maps/site1.yaml \
    --start <x> <y> --goal <x> <y> --out /tmp/sim
#   想测"有人挡路": 加 --phantom "9 1.5 0.35 20 50"  (在(9,1.5)放半径0.35的假人, 20~50s出现)
```

### 6.3 上机流程

```bash
# ① 起定位(你们原来的方式: FAST_LIO + FAST_LIO_LOCALIZATION) —— 我不改这一层

# ② 核对定位与地图的坐标/高度关系(最重要的一步!)
ros2 run tf2_ros tf2_echo map nav_base
#   本包的地图地面在 z=0(找平后), 位姿 z 应该是"地面到基座"那一小段;
#   若 z 差了几米 → 先别往下走, 地图与定位的 z 定义不一致

# ③ 起导航(一条命令; 先空跑速度链)
ros2 launch g1_nav navigation.launch.py \
    map:=$HOME/maps/site1.yaml rviz:=true \
    cmd_vel_topic:=/nav/cmd_vel_preview
#   可选: mission_file:=任务.yaml  dynamic_obstacles:=true  edit:=true(起 RViz 编辑)

# ④ 检查
ros2 lifecycle get /velocity_smoother            # 必须 active
ros2 topic echo /nav3d/plan --once               # 有 3D 路径
ros2 topic hz /nav/cmd_vel_raw                   # ~20 Hz
ros2 topic echo /nav/cmd_vel_smoothed            # 平滑后的速度

# ⑤ 给目标(三选一)
#    a) RViz 里点 "2D Goal Pose"
#    b) 上层程序发 /goal_pose (PoseStamped, frame_id=map)
#    c) 任务链: 发 /nav3d/waypoints (nav_msgs/Path, 每个 pose 一个必经点)

# ⑥ 确认路径合理(不穿墙/不贴边/该上台阶就上台阶)后, 换回真速度:
ros2 launch g1_nav navigation.launch.py map:=$HOME/maps/site1.yaml rviz:=true   # cmd_vel_topic 默认 /cmd_vel

# ⑦ 调试/监控
ros2 topic echo /nav3d/mission_status            # 任务链进度
ros2 topic echo /nav3d/goal                      # 当前真实目标
```

### 6.4 网页版(URL 与操作)

```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/web_viewer.py --map ~/maps/site1.yaml --port 8088
# 打开: http://localhost:8088   (机器人上如果不是本机访问, 加 --host 0.0.0.0)
```
- **左键拖**=旋转, **右键/Shift+左键拖**=平移, **滚轮**=缩放
- **单击**=设起点, **再单击**=设终点 → 自动规划; 面板显示 路径点数/长度/最高点/单次规划耗时/可通行体素数/吸附提示
- 蓝色地形=可通行面的高度场(蓝低红高), 绿点=起点, 红点=终点, 蓝线=路径
- **它用的就是机器人上那套规划器**(同一份 `config/nav3d_g1.yaml`), 差别只在机器人上跑 30 m 滚动窗口 + 实时障碍

### 6.5 想换地图 / 回退 2D

```bash
# 换 3D 地图: 只改 map:= 参数(支持 .yaml/.npz/.bt)
# 回退原来的 2D 导航:
ros2 launch g1_nav navigation_2d.launch.py.bak map:=<对齐的2D栅格图>.yaml rviz:=true
```

---

## 7. 参数说明与调参(`config/nav3d_g1.yaml`, 换机器人只改这一份)

```yaml
robot:
  footprint_radius: 0.35      # 躯干/手臂水平半径(没有 body_segments 时的兜底)
  body_height: 1.35           # 需要净空的总高(G1 约 1.32)
  safety_margin: 0.05         # 额外水平安全边
  step_up: 0.15               # 能上的最大台阶 ← 必须实机标定
  step_down: 0.20             # 能下的最大落差 ← 必须实机标定
  support_xy_radius: 0.10     # 地面支撑水平容差(点云稀疏时可放宽到 0.3~0.4)
  support_depth: 0.20         # 地面支撑垂直容差
  foot_clearance: 0.10        # 脚能直接迈过去的高度 ← 实机标定
  step_reach: 0.50            # 迈步够得着的水平距离 ← 实机标定
  edge_margin: 0.18           # 落脚点周围这个半径内不能有超能力的落差(防贴边踩空)
  body_segments:              # ((z下沿, z上沿, 半径)) 从落脚面算起 ← 实机量
    - [0.10, 0.35, 0.12]      # 小腿+脚
    - [0.35, 1.05, 0.32]      # 躯干+手臂
    - [1.05, 1.35, 0.25]      # 头肩
cost:
  slope_cost: 2.0             # 每米升降的额外代价
  risk_weight: 1.5 ; risk_radius: 0.30        # 贴禁行带惩罚(同阿杰)
  edge_weight: 1.0 ; edge_band: 0.80 ; edge_drop_ref: 0.30   # "离落差越近越贵"
  clear_weight: 1.5 ; clear_band: 0.80        # 净空代价: 走中间(带宽要小于结构宽度)
planner:
  region_margin: [12.0, 30.0] # ROI 先小后大
  max_nodes: 3000000
  max_plan_distance: 30.0     # 滚动窗口(Jetson 上从 20 起)
  replan_period: 1.0
  goal_xy_tolerance: 0.25
controller:
  max_linear: 0.30 ; max_angular: 0.60
  lookahead: 0.60 ; heading_gain: 1.5
  goal_tolerance: 0.25 ; yaw_tolerance: 0.25
  slow_down_slope: 4.0 ; min_speed_scale: 0.35
  emergency_zone: 0.55 ; slow_zone: 1.2 ; resume_hold: 0.5
  obstacle_timeout: 1.0
  stale_plan_timeout: 3.0     # **必须 ≥ 2×replan_period**
```

**标定**: 用 `tools/calibrate.py --show` 看测量方法(步高/下台阶/抬脚净高/身高/三段半径/迈步距离/边缘安全带),
量完 `--write --step-up ... --step-reach ...` 写进配置(自动备份)并当场 `--verify`。

**Jetson 调参配方**(笔记本实测 30 m 窗口 0.4~1.2 s; Orin 大约慢 2~3 倍):

| 单次规划耗时 | replan_period | stale_plan_timeout | 备注 |
|---|---|---|---|
| ≤0.5 s | 1.0 | 3.0 | 默认 |
| 1~2 s | 2.0 | 4.5 | 同时把 max_plan_distance 降到 20 |
| 2~4 s | 3.0 | 7.0 | 再降 max_nodes, 或地图 res 用 0.25 |
| >4 s | — | — | 别硬跑: 先降 res / 缩小窗口 |

---

## 8. 离线验证结果(我已经做完的, 有数字)

### 8.1 测试

| 测试 | 项数 | 结果 |
|---|---|---|
| `test/test_planner3d.py` | 6 | 全部通过(平地安全/10cm坎能踩/60cm墙无解/矮天花板无解/窄缝无解/preblocked 一致) |
| `test/test_scenes3d.py` | **14 个带真值场景** | 全部符合真值(该通的通、该拦的拦、绕行比/爬升高度/走中间/两层不互堵) |
| `test/test_layers3d.py` | 4 | 禁行区能拦能绕、整条禁行判无解、挖空层能放行、注入层不改静态地图 |
| `test/test_io3d.py` | 8 | OctoMap 读/写/往返/剪枝/三态、2D 图 y 向判别、`.bt` 直接当图、`.world` 导入 |
| `test/test_tools3d.py` | 5 | 窄道体检口径、标定脚本、格栅 marker、OctoMap 点云、网页查看器 |
| `pytest test/test_ros_pipeline.py` | 2 | 2 passed(规划出路径 + 任务链推进 + 整条禁行→空路径) |

### 8.2 闭环仿真(假机器人 + 真规划 + 真控制 + TF)

| 场景 | 结果 |
|---|---|
| 合成 **200 m 赛道**(7 个障碍全过) | 796.4 s 走完 196 m; 平均 vx 0.247 m/s; 零指令 0.5%; 到点误差 0.35 m; **横向偏差 均值 0.09 / p95 0.23 m**; 门限全绿 |
| 合成 60 m 段(台阶+绕桩) | 224.6 s 走完 58 m; 平均 0.261 m/s; 零指令 2% |
| **真实厂房图**(116 m 路线) | 700 s 走完 **112.5 m 实际路程**; 横向偏差 p95 0.115 m; 平均 0.161 m/s; 零指令 40.7%(含两次长停顿后自行恢复) |
| **动态障碍(假人挡路)** | 没撞上 ✓ / 期间停住 ✓ / 人走开后继续走并**到达目标** ✓(窗口外零速 6%, 均值 0.283 m/s) |

> 注: 200 m 那次的报告里有一个 `横向偏差最大 10.14 m`, 是**启动瞬间还挂着上一轮 ROS 会话的旧目标**造成的(占采样 0.39%, 全在头 2 秒), 不是跟踪问题。

### 8.3 真图上的数字

| 项 | 值 |
|---|---|
| `map1.pcd` | 419,566 点; 观测最高离地 **10.9 m**; 点云俯视覆盖仅 1,741 m² |
| 3D 格栅(`map1_nav`) | 0.2 m 格, 637×844×21, 占据体素 **1,082,901**; 可走 **12,538 m²** |
| 保守版(`map1_nav_obs3`) | 可走 **6,598 m²**(只铺"点云看过 +3 m"); 占据 644,998 |
| 规划(全图) | 173.95 m / 16 点 / **离障 0.57 m**; 路径高度 0.30 m(贴地) |
| 窄道体检 | 余量中位 +0.89 m, **全程最小 +0.20 m**, 无 <0.15 m 的窄点 |
| OctoMap 往返 | 770,929 体素 → 237,481 节点 + 767,688 叶, 464 KB; 读回**坐标完全一致**; 官方 `edit_octree` 重写后**逐字节相同** |
| 规划耗时 | 30 m 滚动窗口 **0.4~1.2 s**; 200 m 全程一次性(离线)20.5 s |

---

## 9. 还没验证的(必须上机或要 bag) + 风险排序

| 风险 | 为什么没验 | 怎么验 |
|---|---|---|
| **① 实机尺寸/步高** | 现在全是标称值 | `calibrate.py --show` 按方法量, 然后 `--write` 写进配置 → `--verify` |
| **② TF 与地图坐标系一致性** | 仿真里的 TF 是我自己发的假 TF | 上机 `tf2_echo map nav_base`, 看 z 与地面关系; 有疑问就重跑建图带着正确 `--floor-z` |
| **③ 真实点云下的动态障碍** | 只用了"假人点云" | 机器人跑起来, 有人/叉车从前面走过, 看它是否停住并重规划 |
| ④ 速度链到电机 | 只验到 `/nav/cmd_vel_smoothed` | `cmd_vel_preview` 空跑 → 再真速度 |
| ⑤ **rosbag 回放 / ray casting OctoMap** | **没有 bag** | 拿到 bag 后: `tools/replay_bag.sh`; 我还能用 bag 做真正的 ray-casting OctoMap、用真实点云测动态层、量端到端延迟 |
| ⑥ 定位精度对规划的影响 | 需要真机动起来 | 实机跑时观察 `/nav3d/plan` 是否跳、路径是否抖 |
| ⑦ Jetson 上的耗时 | 所有数字是笔记本的 | 机器人上量一次, 按第 7 节表调参 |
| ⑧ 建图质量本身 | `map1.pcd` 有"地面稀 + z 朝下 + 1° 倾斜"的问题 | 用干净数据重建, 或给我 bag 做 ray casting |

---

## 10. 踩过的坑(现象 → 原因 → 现状), 你一定会遇到

| 现象 | 原因 | 现在的处理 |
|---|---|---|
| 地图"缺一块少一块" | 那是**保守版**地图(地板只铺在点云看过的地方), 形状就是雷达脚印 | 演示用 `map1_nav`(完整), 上机建议 `map1_nav_obs3`(安全); 或做第 15 节的中间版 |
| 机器人**卡死不动**, 日志刷"起点附近没有可通行体素" | 位姿 z 被顶到货架顶(1.13 m), 规划器按这个 z 裁 ROI, 把地面那层切掉了 | 规划器加了 `ground_z()` 吸附; 仿真也改成取"最低连续段顶面"。真机上若还有 → 查 TF 的 z |
| 机器人**走走停停**(零速 40%+) | `stale_plan_timeout(1.0) < 规划耗时(1.1)` → 每次都被判"路径超时"停车 | 超时改 3.0(要求 ≥2×replan_period); 真图实测 41%→2% |
| 机器人**来回晃**(往前走又掉头) | 控制器只在 `idx ≥ 新路径长度` 时重置进度, 滚动窗口下新路径更短 → 前视点跑到身后 | 每条新路径一律 `idx=0` |
| 目标**永远到不了**(卡在某个点不动) | 滚动窗口的临时目标是直线插值, 落在墙里/别的连通块 → 判"不连通" | 加了**回退阶梯**(30→18→10.5→6 m), 且目标比窗口近时也给阶梯 |
| 前方**人走了机器人还停着** | 障碍点云一停发, 控制器永远以为障碍还在 | 加 `obstacle_timeout 1.0 s`(超时报警并按无障碍处理); 仿真改成"没障碍也发空帧" |
| RViz 里**后连上来一片空白** | 静态图 marker 只在"机器人移动≥1 m"时才发 | 改成缓存 + 每 10 s 重发 |
| RViz 里**天花板被画成地面** | 表面网格取"每列最高占据" | 加 `mesh_band 1.6`(只画每列最低占据之上 1.6 m 内) |
| 按 README 敲 `ros2 topic pub` 划禁行**不生效** | 订阅只订了 `TRANSIENT_LOCAL`, volatile 发布收不到 | 同时订 volatile + 锁存两种 QoS |
| 别人读我们写的 `.bt` **坐标差一个轴** | OctoMap 子节点序号写反(x/z 互换) | 按 `OcTreeKey::computeChildIdx` 改成 bit0=x/bit1=y/bit2=z; 官方 `bt2vrml` 验证坐标逐位一致 |
| `.bt` 里**纯自由空间整片丢失** | "有无孩子"只按占据叶算, 纯自由分支下不去 | 改成按"全部已知格(占据∪自由)"上传计数 |
| 导出的 `.bt` **几乎没剪枝** | 剪枝按"有几个非空子块"判(最多 8), 64 格以上的实心块判不出 | 改成按"子块里的占据叶数"逐层上传; 加回归测试(0.8 m 实心块→1 个叶) |
| `.world` 导入**几何体全丢** | `sub.reshape(-1)[m]=1` 对非连续视图是拷贝, 写不回去 | 改布尔掩码直接写; 细柱子(3 cm)保底至少占一格 |
| 2D 图铺的地板**在 y 上镜像** | 他们那张 pgm 是"行0=最小y"(非 ROS 标准) | 加 `detect_map2d_y_flip()` 自动判别(实测 8% vs 96%); `--map2d-y auto/standard/flipped` |
| 自动找平**把 z=0 放到地面下方 2 m** | 地面点云稀(整张图只有 18 个内点), 拟合被低处乱点带偏 | 加 `--flip-z/--floor-z` 显式指定; 文档写了怎么量地面 |

---

## 11. 我修过的真 bug(按重要性, 带数字)

> 完整清单在 `src/g1_nav3d/README.md` 第 11 节(28 条)。这里只列**上机会遇到的**:

1. **`stale_plan_timeout` 太小** → 41% 时间在停车, 平均 0.155 m/s; 改成 3.0 后 **0.285 m/s**。
2. **滚动窗口临时目标落在墙里 → 死锁**(真图实测 860 s 一动不动): 加回退阶梯; 修完 112.5 m 路程。
3. **位姿 z 被货架顶带跑 → ROI 把地面切掉 → 死锁 380 s**: 加 `ground_z()` 吸附。
4. **`idx` 不重置 → 机器人来回晃**: 每条新路径 `idx=0`。
5. **障碍点云停发 → 永久停**: 加超时。
6. **RViz 空白 / 天花板画成地面**: 缓存重发 + `mesh_band`。
7. **QoS 不兼容**(`ros2 topic pub` 划禁行不生效): 同时订 volatile + 锁存。
8. **OctoMap 格式**: 子节点序号、剪枝计数、纯自由分支丢失、坐标对齐——四个都修了, 并用 octomap 官方工具**逐字节验证**。
9. **`.world` 栅格化写不回 / 平面地板贴错高度**: 修了 + 加回归测试。
10. **2D 图 y 方向读反**: 自动判别 + 可手动指定。

---

## 12. 上机第一天建议流程(按风险排序, 每步都有"期望/失败怎么办")

| 步 | 做什么 | 期望 | 失败怎么办 |
|---|---|---|---|
| 1 | 机器人上 `colcon build --symlink-install` | 5 个包全编过 | `lidar_pkg` 报找不到 `unitree_sdk2` → 那是 G1 SDK 没 source, 按你们原来的方式配好再编 |
| 2 | 起定位(FAST_LIO + LOCALIZATION) | `/Odometry`、`/cloud_registered` 有数据 | 你们原来的流程 |
| 3 | `tf2_echo map nav_base` | z 与"地面→基座"一致 | z 差几米 → **停**, 说明地图与定位的 z 定义不一致, 回到第 15 节重做地图 |
| 4 | `ros2 launch g1_nav navigation.launch.py map:=... cmd_vel_topic:=/nav/cmd_vel_preview` | 节点全起, `/velocity_smoother` active | 见第 13 节故障表 |
| 5 | RViz 点目标 / 发 `/goal_pose`, 看 `/nav3d/plan` | 路径合理(不穿墙不贴边) | 看第 10 节"卡死/空白/贴边"三行 |
| 6 | `calibrate.py --show` 量实机尺寸 → `--write` → `--verify` | "配置自洽 ✓" | 量完重跑 8.1 测试 |
| 7 | 换场地重新建图(第 6.2 节 ①), 再跑 `audit_clearance.py` | 最小余量 > 0.15 m | 有窄点 → 换 `--floor-only-observed` 或加 `--res 0.1` |
| 8 | 换回 `/cmd_vel`, 先给 **1~2 m 短目标** | 起步平缓、跟路径 | 急停; 看 `/nav/cmd_vel_raw` 量级 |
| 9 | 台阶 / 坡道 / 门口: **先看路径**再从侧面跟着走 | 走中间、不贴沿、上台阶不冲 | 不对就调 `edge_margin/clear_band/step_up` |
| 10 | 有人在前面走过 | 停住等, 人走了继续 | 见第 10 节"人走了还停着" |
| 11 | **录 bag**(`ros2 bag record /cloud_registered /Odometry /tf /tf_static /nav3d/plan /nav/cmd_vel_raw`) | 拿到 bag 后可以离线复盘 | — |
| 12 | 量一次规划耗时, 按第 7 节表调 `replan_period/窗口/超时` | 不再走走停停 | — |

---

## 13. 故障速查

| 现象 | 先查 |
|---|---|
| 机器人不动 | `ros2 lifecycle get /velocity_smoother`(=active?) → `ros2 topic hz /nav/cmd_vel_raw` → `velocity_gate` 日志有没有"失效停车" |
| 规划失败 / 无路径 | 起终点是否落在未知/障碍里; `ros2 topic echo /nav3d/plan --once`; 规划器日志里的 `reason`(有中文说明: 起点附近没有可通行体素 / 终点… / 不连通) |
| 路径穿墙、贴边 | 地图建错了(坐标系/地面高度/2D图 y 向); 重跑 `audit_clearance.py` 看余量 |
| 走走停停 | `stale_plan_timeout ≥ 2×replan_period`? 规划耗时是不是比 replan_period 长? |
| 起步就停 | 前方 0.55 m 内有障碍(局部安全层) → 看 `/nav/obstacles`(nav_adapter 的输出)是否异常 |
| RViz 空白 | 等 10 s(地图 marker 会重发); 看 Fixed Frame 是不是 `map` |
| RViz 里地形不对(天花板/缺块) | 那是地图本身(`mesh_band`/保守版地图); 换 `map1_nav` 对比 |
| 网页点不动/规划慢 | 用 `--map` 换小一点的图; 网页规划是全图一次性规划(几十秒级的图会慢), 机器人上是 30 m 滚动窗口 |

---

## 14. 环境改动记录(不是代码, 但你需要知道)

| 项 | 是什么 | 怎么回退 |
|---|---|---|
| apt 源 | 为了装 nav2 把 tuna 换成 USTC, 备份在 `/etc/apt/sources.list.bak-20261005` | 覆盖回去即可 |
| 装的包 | 97 个 `ros-humble-*`(nav2 全家桶 + `nav2_velocity_smoother`/`nav2_mppi_controller` 等) + `wmctrl` | 一般不用回退 |
| ROS apt key | 用 `signed-by` 方式修好过 key | — |
| OctoMap 工具 | 笔记本上 conda 环境 `env_isaaclab` 里有 octomap 工具(`binvox2bt`/`edit_octree`/`compare_octrees`/`bt2vrml`), 我用它验证过 `.bt` 格式 | 机器人上不一定有, 不依赖它 |
| Python | 工具必须用 `PYTHONNOUSERSITE=1 /usr/bin/python3`(conda 会抢 numpy/scipy) | — |

**不要动的东西**(红线): `FAST_LIO`、`FAST_LIO_LOCALIZATION`、`lidar_pkg`、`g1_nav` 里除导航入口外的任何文件、
`g1_nav/config/nav2.yaml`。要改参数只改 `g1_nav3d/config/nav3d_g1.yaml`。

---

## 15. 地图数据说明(重要, 决定了你能不能导航)

### 15.1 `map1.pcd` 这份数据的四个坑

1. **z 轴朝下**: 地面是一层 5~10 cm 厚的密集平面, 在 **z≈+1.0**(雷达装在机器人上离地约 1 m),
   "上方向"是 **−z**。判据: 按"上=+z"读会有 15% 的点落到地面以下 9 m(不可能)。
   → 建图要用 `--flip-z --floor-z 1.0`。
2. **地面很稀**: 地面点只有薄薄一层(所以"地面支撑"判据会断), 必须用**同源 2D 图补地板**。
3. **2D 图 y 方向是反的**(行 0 = 最小 y): 工具会自动判别, 日志里会打 `flip_y=True (标准 8% / 翻转 96%)`。
4. **2D 图 99.4% 全白(可走) + 0% 未知**: 直接用会让机器人"哪都敢走"(可走面积比点云实际覆盖大 7 倍)。
   → 上机建议 `--floor-only-observed 3.0`(保守版), 或者做下面的"中间版"。

### 15.2 几份地图(都在 `~/maps/`)

| 文件 | 怎么来的 | 用途 |
|---|---|---|
| `map1_nav.yaml` | flip+找平+2D 图补地板(整张) | **演示/看效果**(完整连续, 12,538 m²) |
| `map1_nav_obs3.yaml` | 上面 + `--floor-only-observed 3.0` | **上机推荐**(只在点云看过的地方走, 6,598 m²) |
| `map1_nav_obs.yaml` / `_obs5` | 膨胀 2 m / 5 m | 更保守 / 更宽松 |
| `map1_up.yaml` | flip+找平, z 带开到 4.5 m | 想看厂房上部结构时 |
| `map1_plain.yaml` | 只体素化点云(不补地板) | 基准对比(可走面会碎成小块) |
| `course_200m.yaml` | 合成 200 m 障碍赛道 | 离线验收(台阶/绕桩/斜坡/独木桥/螺旋/对称坡/S桥) |
| `~/maps/test_scenes/*.yaml` | 14 个带真值场景 | 语义回归 |

### 15.3 我建议的"中间版"地图(没做, 20 分钟)

把 2D 图里**没扫到的白区改成未知(灰度 205)**, 重出一份: 扫过的地方连续完整、没扫过的不敢走。
做法: 用点云俯视覆盖范围(膨胀 1 m)去 mask 那张 pgm, 再把 mask 外的像素置 205 → 重新 `build_map`。

---

## 16. 文件索引(`src/g1_nav3d/`, 5555 行 Python)

| 文件 | 干什么 |
|---|---|
| `g1_nav3d/voxelmap.py` | PCD 读写(ascii/binary)、体素化、存/取、OctoMap `.bt` 双向、2D 图工具、y 向判别、找平 |
| `g1_nav3d/planner3d.py` | 五层栅格、人型可通行判据、26 邻域图、Dijkstra、代价、simplify/smooth、`path_clearance` |
| `g1_nav3d/planner_node.py` | 在线规划节点(滚动窗口/回退阶梯/动态障碍/任务链/禁行挖空/可视化 marker) |
| `g1_nav3d/controller_node.py` | 路径跟踪(纯跟踪/台阶减速/三档安全层/到点转正) |
| `g1_nav3d/map_edit_node.py` | RViz 点选地图编辑(block/free/undo/clear/save/list) |
| `g1_nav3d/scenes.py` | 14 个带真值合成场景 |
| `g1_nav3d/params.py` | 读 YAML 配置 |
| `config/nav3d_g1.yaml` | **唯一需要为换机器人/换场地改的配置** |
| `launch/nav3d.launch.py` | 独立包的启动(3D 导航 + 复用原 adapter/gate/smoother) |
| `tools/build_map.py` | PCD/2D图/OctoMap → 3D 格栅(+导出 .bt) |
| `tools/import_world.py` | `.world/.sdf` → 3D 格栅 |
| `tools/plan_preview.py` | 离线出图(俯视/3D/GIF) |
| `tools/web_viewer.py` + `web/index.html` | 网页版(点选起终点→规划) |
| `tools/show_voxels.py` | 3D 格栅方块视图(RViz) |
| `tools/publish_octomap.py` | OctoMap 点云视图(RViz, 三态) |
| `tools/audit_clearance.py` | 窄道体检 |
| `tools/calibrate.py` | 实机标定 + 验证 |
| `tools/sim_loop.py` | 闭环仿真(+假人) |
| `tools/replay_bag.sh` | bag 回放 |
| `tools/make_course.py` / `make_test_scenes.py` / `plan_full_course.py` | 赛道/场景/全程规划 |
| `rviz/nav3d.rviz` / `voxel_view.rviz` / `octomap_view.rviz` | 三套 RViz 布局 |
| `test/test_*.py` | 6 套测试(见 8.1) |
| `docs/PREFLIGHT.md` | **上机前一页纸检查清单** |
| `README.md` | 完整技术文档(含 28 条修复记录、阿杰对照表、性能合同) |

---

## 17. 参考资料

| 资料 | 地址/位置 | 说明 |
|---|---|---|
| 阿杰 `jie_3d_nav` | <https://gitee.com/s-robot/jie_3d_nav> | 我参考的实现; 关键文件 `octo_planner/src/jie_path_node.cpp`(26 邻域 A*)、`d1_controller.cpp`(前视点+横移) |
| OctoMap `.bt` 格式 | octomap 源码 `AbstractOccupancyOcTree.h` / `OccupancyOcTreeBase.hxx` | 我用它对着写/读, 并用官方 `edit_octree` 做了逐字节验证 |
| 你们原来的 2D 导航 | `src/g1_nav/config/nav2.yaml` + `launch/navigation_2d.launch.py.bak` | 对比用 |
| 本包技术文档 | `src/g1_nav3d/README.md` | 最全; 第 11 节是 28 条修复记录 |
| 上机清单 | `src/g1_nav3d/docs/PREFLIGHT.md` | 建议打印 |

---

## 18. 术语表(免得我们对不上)

| 说法 | 意思 |
|---|---|
| **3D 格栅图 / 3D 体素图 / occupancy grid** | 同一件事: 空间切成 3D 格子, 每格标 占据/自由/未知 |
| **OctoMap(.bt)** | 同一件事的**压缩存法**: 八叉树, 格子可大可小; 可无损互转, 也能直接当 `map_file` |
| `traversable` | 规划器算出来的"机器人能站/能走"的格子 |
| `preblocked` | 阿杰那套启发式: 贴高墙 / 悬空 的禁行格 |
| 滚动窗口 | 只规划前方 30 m(控耗时/内存), 不是整图 |
| 回退阶梯 | 滚动窗口的临时目标不连通时, 依次退到 18/10.5/6 m |
| 局部安全层 | 控制器的三档: 急停 0.55 m / 减速 1.2 m / 恢复滞环 0.5 s |
| `--flip-z` | 地图 z 朝下时翻正(`z' = floor_z − z`) |

---

## 19. 交接检查清单(你先跑这几条确认环境没问题)

```bash
# 1) 包和文件都在
ls ~/nav_ws3d/src                       # 期望: FAST_LIO FAST_LIO_LOCALIZATION g1_nav g1_nav3d lidar_pkg verify_untouched.sh
# 2) 没动定位建图
~/nav_ws3d/src/verify_untouched.sh       # 期望: 三个包"一致 ✓", g1_nav 只有导航入口不同(+.bak)
# 3) 能编
cd ~/nav_ws3d && source /opt/ros/humble/setup.bash && colcon build --symlink-install
# 4) 离线测试全绿
cd src/g1_nav3d && for t in test_planner3d test_scenes3d test_layers3d test_io3d test_tools3d; do
  PYTHONNOUSERSITE=1 /usr/bin/python3 test/$t.py | tail -1; done
# 5) 网页能开(拿一份现成地图)
PYTHONNOUSERSITE=1 /usr/bin/python3 tools/web_viewer.py --map ~/maps/map1_nav.yaml --port 8088
#    浏览器 http://localhost:8088 → 点两下应该出路径
# 6) 看下上机清单
cat docs/PREFLIGHT.md
```

以上 6 步都过, 就可以按第 12 节上机了。

---

## 20. 最后: 我建议的下一步(按优先级)

1. **上机按第 12 节走一遍**(重点是第 3 步 TF 核对和第 6 步实机标定)。
2. **录一段 bag 给我**(或自己跑), 我/你可以用它做: 真实回放、ray-casting OctoMap、真实点云下的动态障碍验证、端到端延迟测量。
3. **换场地重新建图**时, 用第 6.2 节的模板 + 第 15.1 节的四个坑对照着看日志。
4. **要更细的地图**就用 `--res 0.1`(内存×8、规划约 1.5 s), 场地里有 10~20 cm 的窄缝/细障碍时必须用 0.1。
5. 想加"卡住自动恢复(后退/原地转)"或"3D 版 DWA 局部绕行", 说一声——这两件我都没做, 都在 `controller_node.py` 里可以加。
