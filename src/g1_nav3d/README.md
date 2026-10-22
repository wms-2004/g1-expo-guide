# g1_nav3d — 宇树 G1 三维导航

地图去房顶（2026-10-17）：统一建图入口在最终PCD保存完成后，自动按附近已观测地面上方2.3m过滤高处点；原始PCD与全部保留字段/坐标留存。导航准备同时重建3D/2D图；全局定位的参考地图与实时ICP输入共用经哈希校验的地面高度规则。连通楼梯/坡道保留累计高度，低矮横梁仍作为障碍保留。配置见 FAST_LIO_LOCALIZATION/config/map_height.yaml，重叠楼层仍需分别建图。换图后需重新做定位并选择该图航点。下方“定位匹配未改”的描述属于此前版本；本次新增了全局ICP输入过滤，未改惯性里程计前端。

绕柱子修正（2026-10-17）：紧急防撞距离为 **0.40m**。慢速检查沿实际指令的转弯圆弧，
并覆盖当前平滑指令和实测运动的转向过渡；轨迹外的柱子不再同时压低前进与转向速度。
真正位于扫掠轨迹内的障碍按反应时间与制动距离限速并请求绕行。保留碰撞、无路、失联和SDK异常停车。
绕柱修改已做现场点云回放和隔离ROS验证，用户反馈这些站点已基本能走；用户已反馈每站5秒停留能实现；新增朝向对齐仍需实机确认。

当前默认逻辑（2026-10-17）：**到站按保存的箭头对齐，停留5秒，再继续下一站**。整条任务共用路线。
位置范围仍为 **0.6m**，支撑高度保护不变。默认启用 `mission.waypoint_align_heading: true`，
以 `mission.waypoint_yaw_tolerance` 的 **±10°** 为朝向范围；位置与朝向同时进入范围一次即锁定到站。
大误差时平地原地转向上限0.8rad/s，小误差时转向下限0.25rad/s，比例增益2.0；按实测转动速度提前减速（阻尼0.75），减轻转过头。楼梯/坡道仍受0.4rad/s限制。始终不发前进速度；速度桥抑制平滑器的前进残留。
确认到站后立即开始5秒零速停留，不再要求转到±3°、角速度变小或稳定0.35秒。
停留期间机体摆动或定位小幅偏移不会重新对齐、补位置或重启计时；最后一点同样锁定，停留结束后完成任务。
未填写朝向时保持到站方向。音频元数据保存但不播放。没有恢复旧的平移站稳确认门槛。
确认到站之前，位置超出0.6m或高度不符时先低速回到到点范围，再对齐；不在范围外边走边强转。
转向持续无响应6秒、30秒内无法对齐则停车并取消；真实障碍/传感器等待不计入转向超时。
取消或新任务清除旧转角、计时与回执。角度精度以定位估计为准，本次新版尚未实机验证。

整个任务共用一次 `/nav3d/mission` 和一个时间戳，不在中间站点重置路径或 SDK 桥授权。
前视范围限制在当前必经点，进入范围后才开放下一段；回环、重复点按顺序推进。
前方被挡时停车并按顺序重规划全部剩余站点，避免绕行跳过未通过的站点。
正常路径每2秒发送心跳，保留跟踪进度；局部障碍、定位/里程计/点云失效和取消仍停车。
路径转弯与站点保存朝向分别处理；到站朝向和5秒停留均合格后才发送该站过站回执。

平地上限1m/s、0.8rad/s；楼梯/坡道0.2m/s、0.4rad/s，真实支撑高度保护继续生效。
不使用相机视觉；FAST-LIO/ICP继续提供位姿，原厂SDK负责步态。
实现见 `mission_route.py`、`planner_node.py`、`controller_node.py`、`waypoint_node.py`、`path_tracking.py`。
配置 `mission.continuous: true` 是当前默认；下方旧到站转向、站稳、音频和滚动子目标记录属于历史逻辑。

把原来 `g1_nav` 的**二维导航**换成**三维体素导航**, 让 G1 具备"看着 3D 环境选路、
能迈过矮障碍"的能力。**定位、建图、配准一个字节都没动**。

## 1. 边界: 什么被替换了, 什么原样保留

| 模块 | 归属 | 处理 |
|---|---|---|
| FAST_LIO / FAST_LIO_LOCALIZATION / lidar_pkg (建图 + 双重 ICP 定位) | 原包 | **不动** |
| `nav_adapter`(定位接口: `/cloud_registered` + `/Odometry` → `/nav/odom`、`/nav/obstacles`、TF) | 原包 `g1_nav` | **不动**, launch 里原样调起来 |
| `velocity_gate`(失效停车 + 限速闸门) | 原包 `g1_nav` | **不动**, 参数文件原样复用 |
| `velocity_smoother`(加减速平滑) | nav2 | **不动**, 参数文件原样复用 |
| `map_server` + `planner_server` + `controller_server` + `bt_navigator`(二维导航) | nav2 + `g1_nav/config/nav2.yaml` | **被本包替换** |
| 地图格式 | — | 3D 格栅图(均匀格子 `.npz`+`.yaml`)**与 OctoMap(`.bt`)等价互通**, 两种都能当 `map_file` 直接喂给规划节点 |
| 速度出口 | — | 仍然走 `/nav/cmd_vel_raw → velocity_smoother → velocity_gate → /cmd_vel → G1 SDK 桥` |

也就是说: 上位机看到的"我在哪"(TF `map → nav_base`)和"前面有什么"(点云)全部来自你验证过的定位,
本包只负责"去哪儿、怎么走、发多快"。

## 2. 数据流

### 2.0 使用流程(速查)

> **先说术语**: "3D 格栅图" = "3D 体素图" = "3D 占用栅格(occupancy grid)" —— 都是同一件事:
> 把空间切成 3D 格子、每格标 占据/自由/未知。**OctoMap(.bt) 也是 3D 格栅**, 只是用八叉树
> 压缩存储(格子可大可小)。三者可以无损互转, 所以本包**两种格式都能当地图直接吃**:
> `map_file:=xxx.npz/xxx.yaml` 或 `map_file:=xxx.bt` 都行(导出 .bt 时会顺手写一份同名
> `.yaml` 存 meta, 这样"找平变换"之类的信息不会丢)。

```
离线(不动机器人)                          上机
──────────────────────────────           ──────────────────────────────
① 建图  PCD → 3D 体素图(.npz/.yaml)      ⑤ 起定位(你原来的 FAST-LIO + 双重 ICP)
   tools/build_map.py                    ⑥ 核对 TF map→nav_base 的 z 与地面关系
② 自测  5 个离线测试全绿                  ⑦ ros2 launch g1_nav3d nav3d.launch.py
③ 看图  网页版点选起终点出路径            ⑧ 速度链空跑(cmd_vel_preview)
   tools/web_viewer.py                   ⑨ 给目标(/goal_pose 或任务链)
④ 体检  窄道余量 + 实机尺寸标定           ⑩ 监控 /nav3d/plan、/nav/cmd_vel_raw
   tools/audit_clearance.py              ⑪ 出问题查 docs/PREFLIGHT.md
   tools/calibrate.py
```

**最短路径(三条命令)**:

```bash
/usr/bin/python3 tools/build_map.py 地图.pcd --out ~/maps/x --res 0.2 --to-octomap ~/maps/x.bt
/usr/bin/python3 tools/audit_clearance.py --map ~/maps/x.yaml --start 0 0 0.3 --goal 20 0 0.3
ros2 launch g1_nav3d nav3d.launch.py map:=$HOME/maps/x.yaml rviz:=true    # 用 x.bt 也行
```

```text
FAST_LIO ──/cloud_registered──┐
        └─/Odometry──┐        │
                     ▼        ▼
              nav_adapter(原有, 不改) ──/nav/odom──▶ velocity_gate(原有, 不改)──/cmd_vel──▶ G1 SDK
                     │                    ▲
                     └──TF map→nav_base──┐│
                                          ││
 PCD 点云 ──tools/build_map.py──▶ 3D 体素图(.npz/.yaml)
                                          │
                                          ▼
                    nav3d_planner(本包) ──/nav3d/plan──▶ nav3d_controller(本包)
                       ▲  完整规划+局部修补     3D 路径          │ /nav/cmd_vel_raw
                       │                                        ▼
                 /goal_pose(RViz 或上层)                velocity_smoother(nav2, 参数同原包)
```

## 3. 参考了什么(机器人工匠阿杰 `jie_3d_nav`)

参考仓库: <https://gitee.com/s-robot/jie_3d_nav>(ROS 2 Humble, 面向智元 D1 机器狗)。
我们**沿用它的算法骨架**, 用 NumPy/SciPy 重写, 没直接搬它的 C++/OctoMap/Open3D 依赖。

沿用的部分:

1. **PCD → 三维格栅** 的思路: 点云体素化, 每个体素"占据/空"两态(`jie_octomap` 的 `pcd_to_octomap_node`)。
2. **三层栅格结构**(`octo_planner/src/jie_path_node.cpp`):
   - `occupied`: 点云占据体素;
   - `preblocked`: 两条启发式 —— (a) 脚下有地面但旁边是一堵**高于抬腿高度**的墙(防"顺着墙缝爬上去"),
     (b) 悬空/边沿格子(下面一格是空的);
   - `traversable`: `occupied` 之外、有**地面支撑**、且机体体积不碰任何东西的格子;
   - `risk`: 沿着 `preblocked` 生成的代价带(阿杰的 `preblocked_costmap`, 半径 3 格、权重 1.5)。
3. **地面支撑判据**: 往下 `support_depth`、水平 `support_xy_radius` 内有占据就算"有地"(阿杰的
   `hasGroundSupport`), 用来容忍点云地板上的缝隙。
4. **26 邻域 A\*** + 风险代价 + 起终点吸附(`findNearestFreeCell`) + 路径发布与可视化。
5. **可外部注入禁行层**(阿杰的 `external_preblocked_markers`) → 我们用 `/cloud_registered`
   实时点云往局部注入动态障碍。

## 4. 改了阿杰的什么(为什么不能照搬)

阿杰那套是给**带腿机器狗**的, 这里每一条都对着 G1 的实际差别改:

| 项 | 阿杰(D1 机器狗) | 本包(G1 人型) | 原因 |
|---|---|---|---|
| 机体体积模型 | 半径 0.20 的**球**(`isCellTraversable`), 只查同层与上方 | **分段圆柱** `body_segments`: 小腿/脚 `[0.10,0.35] r0.20`、躯干手臂 `[0.35,1.05] r0.32`、头肩 `[1.05,1.35] r0.25` | 人型个子高、上半身宽: 既要保证 1.35 m 内净空(在 1.0 m 高的矮空间下**直接禁行**), 又不能因为腿粗而"迈不过 10 cm 的坎" |
| 脚部处理 | 球体积从地面算起 | 增加 `foot_clearance = 0.10 m`: 低于脚抬升高度的障碍**不挡靠近**, 因为脚是跨/踩过去的 | 这正是"越障"的来源: 10 cm 坎能踩上去, 60 cm 墙仍然过不去 |
| 台阶高度 | 隐式等于 1 个格(所以例子用 `resolution:=0.5`) | 显式 `step_up / step_down`, 换算成 A* 允许的层间跳变格数, 并同步放宽 preblocked 的"高墙"判据 | 狗可以 0.5 m 一格地爬, G1 的步高是有限的实测值, 必须能配 |
| 地图格式 | OctoMap `.bt` + Open3D + Qt/VTK GUI + Web 页面 | 压缩 NumPy 体素图 `.npz` + `.yaml` 元数据 | 免掉 Open3D C++/Qt/VTK/rosbridge 依赖, 上机少一个装不上的包; 体素图直接 numpy 索引, 规划快 |
| 代价/搜索实现 | C++ + `std::priority_queue` A* | SciPy `csgraph.dijkstra` + 稀疏图(同样 26 邻域) | C 速度、代码短, 1 Hz 重规划够用; 想换 A* 只改 `_graph/plan_path` |
| 规划范围 | 整张 OctoMap | **ROI 裁剪**: 按起终点外扩(`region_margin` 12 m→30 m), 竖直方向自动留出"脚下支撑 + 头上净空" | 大图上整图建图会爆内存/变慢; 也修掉过"裁剪把天花板裁没了导致钻进 1 m 洞"的坑 |
| 控制 | `d1_controller`: 球心偏移 + 横移(`enable_lateral_motion: true`) | `nav3d_controller`: 纯跟踪, **只出 vx/wz**, 并按前方地形起伏降速 | G1 用 SDK 步态走, 不横移; 越高的坎越要慢 |
| 定位/驱动 | Odin 1 驱动 + `d1_bringup`/`d1_description` | FAST-LIO + 双重 ICP(已有), TF `map → nav_base` | 你现有定位已验证准确, 不重造 |
| 速度输出 | 直接给 D1 底盘 | 仍走 `/nav/cmd_vel_raw → smoother → velocity_gate → /cmd_vel` | 保留原包的安全闸门与失效停车 |

## 5. 模块

```text
g1_nav3d/
├── g1_nav3d/voxelmap.py       # PCD 读取(ascii/binary) + 体素化 + 存取 + 坐标换算
│                              #   + **OctoMap .bt 读写**(标准格式, 已验证与 octomap 工具互通)
├── g1_nav3d/planner3d.py      # 三层栅格 + 分段圆柱机体 + 26 邻域 Dijkstra/A* + 路径简化
├── g1_nav3d/scenes.py         # 合成测试场景(平地/台阶/高墙/矮天花板/窄缝)
├── g1_nav3d/params.py         # 一份 YAML 配置, 线上线下共用
├── g1_nav3d/planner_node.py   # 在线规划: TF 位姿 + 动态障碍 + 1 Hz 重规划
│                              #   + 人工禁行/挖空层
├── g1_nav3d/waypoint_node.py  # 航点草稿、编号显示、到达确认后顺序派发新 Goal
├── g1_nav3d/waypoint_panel.py # 添加、修改、排序、保存/载入、开始/取消任务面板
├── g1_nav3d/controller_node.py# 路径跟踪 → /nav/cmd_vel_raw
├── g1_nav3d/map_edit_node.py  # RViz "Publish Point" 直接划禁行/擦除噪声(替代 Qt/VTK GUI)
├── config/nav3d_g1.yaml       # G1 尺寸/步高/代价/话题(换机器人只改这份)
├── launch/nav3d.launch.py     # 规划 + 跟踪 + 复用原有 adapter/gate/smoother(+RViz)
├── tools/build_map.py         # PCD → 3D 体素图
├── tools/import_world.py      # Gazebo .world/.sdf → 3D 体素图(不需要装 Gazebo)
├── tools/plan_preview.py      # 离线预览: 俯视图 / 3D 图 / 行走 GIF
├── tools/web_viewer.py + web/ # 网页看地图/选起终点/规划(零依赖, 不用 rosbridge)
├── tools/sim_loop.py          # 闭环仿真: 假机器人 + 规划 + 控制 + 跟踪质量指标
├── tools/replay_bag.sh        # rosbag 回放(单命令, 带输入话题自检)
├── tools/make_course.py       # 200 m 障碍赛道生成
├── tools/plan_full_course.py  # 全程赛道规划 + 窄桥两种强制方案对比
├── tools/audit_clearance.py   # 窄道体检: 余量场 + 全程最小余量 + 最紧的几处
├── tools/calibrate.py         # 实机尺寸/步态标定写进配置, 并当场验证"该上的上得去"
├── tools/publish_octomap.py   # 把 .bt 发成点云, 配 rviz/octomap_view.rviz 转着看
├── tools/show_voxels.py       # 把 3D 格栅按"一个个方块"发出来看(voxel_view.rviz)
├── docs/PREFLIGHT.md          # 上机前一页纸检查清单
└── test/test_planner3d.py     # 六项语义测试(不需要 ROS, 20 秒跑完)
```

## 6. 用法

### 6.1 建 3D 地图(离线一次)

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 tools/build_map.py /path/to/map.pcd --out ~/maps/xxx --res 0.1
# 大图先把点云裁到作业区域, 或者 --res 0.15; 格栅上限 6000 万格, 超了会提示
# 点云地板稀疏时(FAST-LIO 图常见), 用同源 2D 图补一层连续地板:
/usr/bin/python3 tools/build_map.py map.pcd --out ~/maps/xxx --res 0.2 \
    --floor-from-map ~/slam&livox/ws_slam/maps/map1.yaml --floor-z 1.3
# 地面不水平(建图没跟重力对齐)时, 拟合地面平面并整图找平:
/usr/bin/python3 tools/build_map.py map.pcd --out ~/maps/xxx --res 0.2 --level-map \
    --floor-from-map .../map1.yaml            # 找平后地平面 z=0, --floor-z 可省略
```

**地面看不清楚时怎么办**(实测 `map1.pcd`: 天花板很密、地面很稀, 自动拟合只有 18 个内点,
会把 z=0 放到地面下方 2 m 去) —— 那就别让工具猜, 直接给数:

### 6.1.1 大厂房/高空间: 只留"导航要用的那一层"

机器人走路只吃 **0~2.5 m** 这一段的障碍(货架腿、机器、墙脚、门框), 厂房屋架多高跟它没关系。
实测 `map1.pcd`(工厂, 屋架到 10.9 m): 0~1 m 有 17 万点、2~4 m 有 4.6 万点, **4 m 以上只剩 2.1%** ——
高处本来就采不到几个点, 画进去只会让图变脏、还让规划变慢。做法就是建图时把 z 带切到 0~3 m:

```bash
/usr/bin/python3 tools/build_map.py map1.pcd --out ~/maps/map1_nav --res 0.2 \
    --flip-z --floor-z 1.0 --level-map --floor-from-map .../map1.yaml \
    --z-min -0.5 --z-max 3.0            # ← 只留地面到 3 m 这一段
```

> **注意 `--flip-z` 的方向判据**: 地图坐标原点就是机器人起始位姿(= 雷达位置, 离地约 1 m)。
> 如果最密的那层薄平面离原点 1.0~1.35 m, 那就是**地面**(雷达正下方), "上"是 −z;
> 判断依据是"另一侧的点会不会落到地面以下" —— 实测 `map1.pcd` 按"上=+z"读会有 15% 的点
> 掉到地面以下 9 m, 不可能; 按"上=−z"读只有 5% 落在 1.7 m 内(漂移量级) ✓

> **注意 2D 图的 y 方向**: 自己写的 `pcd->pgm` 脚本经常是"图像第 0 行 = 最小 y",
> 和 ROS 标准(第 0 行 = 最大 y)相反。实测 ws_slam 的 `map1.pgm` 就是这种: 按标准读
> 只有 **8%** 的黑格能对上点云切片, 翻转后 **96%**。`build_map.py` 现在默认
> `--map2d-y auto` —— 有 PCD 时会自己比一遍两种读法并选对的那个, 日志里会打出来。

```bash
# 先量: 每列最低点/最密平面在哪 —— 地面是一层薄面, 天花板上面什么都没有
/usr/bin/python3 -c "import numpy as np,sys; sys.path.insert(0,'.');
from g1_nav3d.voxelmap import read_pcd; z=read_pcd('map1.pcd')[:,2];
print(np.percentile(z,[1,25,50,75,99]))"

# 显式指定地面高度(地面在 z=-1.05), z 轴朝下时再加 --flip-z
/usr/bin/python3 tools/build_map.py map1.pcd --out ~/maps/map1_ok --res 0.2 \
    --z-min -2.2 --z-max 1.6 --floor-from-map map1.yaml --floor-z -1.05
# 若地图 z 轴朝下(地面在 +z 一侧、"上"是 -z): 加 --flip-z --floor-z <原图地面高度>
```

### 6.2 先离线看规划效果(不动机器人)

```bash
/usr/bin/python3 tools/plan_preview.py --map ~/maps/xxx.yaml --out /tmp/preview
# 出 /tmp/preview_top.png(俯视) /tmp/preview_3d.png(三维) /tmp/preview.gif(行走动画)
# 大图必须 --crop x0 x1 y0 y1 z0 z1 先裁; 点云稀疏时 --support 0.4 放宽地面支撑
# 也可以直接跑合成场景验证越障语义:
/usr/bin/python3 tools/plan_preview.py --scene step10 --start 1 1.5 0.05 --goal 11 1.5 0.05 --out /tmp/step
```

### 6.3 语义自测(改参数/换机器人后先跑这个)

```bash
cd ~/g1_nav_ws/src/g1_nav3d && PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_planner3d.py
```

### 6.4 上机(定位已经在跑的情况下)

```bash
ros2 launch g1_nav3d nav3d.launch.py map:=$HOME/maps/xxx.yaml rviz:=true
# RViz: "2D Goal Pose" 点在目标点; 也可让上层程序发 /goal_pose
# 调试: ros2 topic echo /nav3d/plan --once, ros2 topic echo /nav/cmd_vel_raw
```

> **找平过的地图要注意坐标系(实测踩过)**: 用 `--level-map` 生成的地图, 内部规划在"找平坐标系"
> (地面 z=0), 而 TF/`/goal_pose`/点云仍然是 FAST-LIO 的原始 `map` 系 —— 节点会自动换算,
> 上层不用管。但**别人给 TF 或目标点时, z 必须按原始图的真实地面高度给**, 不能想当然给 0.3:
> 用真图 `map1.pcd` 实测时, 找平系地面 z=0.2 的点在原图 `map` 系是 `(21.8, 36.5, -2.06)`,
> 我当时随手写了 `z=0.3`, 规划器看到的机器人就跑到 `z=2.43` 去了, 直接报"起点附近没有可通行体素"。
> 换算方法: 地图 yaml 的 `meta.level_transform` 是 原图→找平 的 4x4, 反着乘回去就是原图坐标。

### 6.5 和 OctoMap 互转(给 RViz Octomap / octomap 工具链用)

**本包把 OctoMap 当"一等公民"**: 3D 格栅图(均匀格子)和 OctoMap(八叉树)是同一份数据的两种
存法, `.bt` 可以直接当 `map_file` 用, 也可以随时互转:

```bash
# 本包体素图 -> 标准 OctoMap 二进制 OcTree(.bt)
/usr/bin/python3 tools/build_map.py --from-octomap in.bt --out ~/maps/xxx            # .bt -> 本包
/usr/bin/python3 tools/build_map.py map.pcd --out ~/maps/xxx --to-octomap out.bt     # PCD -> 本包 + .bt
ros2 run g1_nav3d nav3d_planner --ros-args -p map_file:=out.bt                      # .bt 直接当图用
```

格式按 octomap 源码实现(每节点 2 字节位掩码, `01`=占据叶 / `10`=空闲叶 / `11`=继续递归,
键 = `floor(p/res)+32768`), **不是"自己发明的一种 bt"**:

* 本机用 octomap 官方工具验证过: `bt2vrml` 读本包写出的 .bt, 输出的坐标和真值逐位一致;
  `edit_octree` 重写本包文件后 `size` 字段与本包写入的完全相同(19 万格地图实测);
* `test/test_io3d.py` 里既测"读 octomap 自己写的 .bt 坐标对不对", 也测"本包往返坐标完全一致"。

**两种口径, 按需要选**(OctoMap 是"占据/自由/未知"三态的**立体**占用体积, 不是点云):

```bash
# ① 只写占据(文件最小, 其余算未知): 适合"我只要障碍物"
build_map.py map.pcd --out ~/maps/x --to-octomap ~/maps/x.bt

# ② 三态: 再把"2D 图可走区域 × 地面上 H 米"写成已知自由叶 -> 真正的 3D 占用体积
build_map.py map.pcd --out ~/maps/x --floor-from-map map.yaml --floor-z -1.05 \
    --to-octomap ~/maps/x.bt --octomap-free-height 2.0
```

注意: 本包的地图只存"占据", **不做 ray casting**(那需要每条扫描线的传感器位姿, 得从 bag 里拿),
所以"自由"这件事来自同源 2D 图 —— 这比不写要好: 拿到 `.bt` 的下游(RViz Octomap 显示、
规划插件、别的包)才能知道"哪里是空的、哪里是没看过", 而不是把未知也当成空地。

**转着看它**(不用装 octomap_rviz_plugins):

```bash
# 终端 1: 把 .bt 发成两条点云(红=占据 /octomap/occupied, 蓝=自由 /octomap/free)
/usr/bin/python3 tools/publish_octomap.py --bt ~/maps/map1_ok_free.bt --max-points 250000
# 终端 2: 用配套的 RViz 配置打开(左键拖=旋转, 滚轮=缩放, Displays 里可单独开关自由层)
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix g1_nav3d)/share/g1_nav3d/rviz/octomap_view.rviz
```

大叶会多采几个点(否则 0.4 m 的块只剩一个点看不清), 每 5 s 重发一次给后连上来的 RViz。

### 6.6 Gazebo .world / .sdf 场景直接变成体素图(不用装 Gazebo)

```bash
/usr/bin/python3 tools/import_world.py 场景.world --out ~/maps/scene --res 0.1 \
    --floor-thickness 0.3          # >0 时把 <plane> 无限地面铺成一层地板
/usr/bin/python3 tools/import_world.py 场景.world --list     # 只打印解析到的几何, 不写文件
```

支持 `<box>/<cylinder>/<sphere>/<plane>`、`<pose>`(6 维 rpy 或 7 维四元数)、URDF 的
`<origin xyz rpy>`, 嵌套 model/link/collision 的位姿逐级叠加; `<mesh>`/`<heightmap>`/
`<include>` 会打印警告跳过。**任何几何体都不会被静默丢掉**: 细到 3 cm 的桩子在 0.1 m
体素下也会保住至少一格(实测 5 根桩都能挡住路径、逼出绕行)。
`test/fixtures/mini.world` 是随包的样例, `test/test_io3d.py` 会导入它并跑规划。

### 6.7 网页版: 看地图 / 选起终点 / 规划(零依赖, 不需要 rosbridge)

```bash
/usr/bin/python3 tools/web_viewer.py --map ~/maps/xxx.yaml --port 8088
# 浏览器开 http://localhost:8088 ; 左键拖=旋转, 右键/Shift 拖=平移, 滚轮=缩放
# 单击=设起点, 再单击=设终点 -> 自动规划; 右侧面板显示长度/最高点/耗时/可通行体素数
```

服务端直接用同一份 `config/nav3d_g1.yaml` 调 `plan_path`, **网页上看到的路径就是机器人上跑的那条**;
只读地图, 不改任何文件。前端是手写 canvas + 画家算法(没有 three.js/rosbridge 依赖),
所以机器人在场上没有外网也能用。

### 6.8 任务约束: 必经点 + 人工禁行/挖空(RViz 直接划)

```bash
# ① 统一导航：自动启动定位、规划、速度桥和航点面板
bash /home/unitree/nav_ws/start_navigation3d.sh
# RViz “航点方向”按住选位置、拖出方向、松开加入；Publish Point 只添加位置。
# 面板可修改朝向、排序、保存/载入，并为每点选择/更换/清除音频（WAV、MP3 等）。
# 点击“开始执行”才会顺序导航；“取消并停车”结束任务。
# 每点停车；填写朝向则先对齐，站稳后用 G1 机身扬声器播放，放完再进入下一点。
# 音频自动转为 16kHz 单声道 WAV 并保存在 ~/nav_ws/audio，独立文件不会在排序时串点。
# 默认保存 ~/nav_ws/missions/waypoints.yaml，载入只恢复草稿。
# 保存格式可带 audio: /home/unitree/nav_ws/audio/xxx.wav；旧的坐标数组格式仍可载入。
# 指定任务文件：
bash /home/unitree/nav_ws/start_navigation3d.sh mission_file:=$HOME/maps/course_mission.yaml
# mission.yaml 长这样:
#   waypoints: [[16,0,0.05],[42,0,0.05],[94,0,0.15],[172,0,0.15]]
#   blocked_zones: [{center: [120,0,0.5], size: [1,1,1]}]     # 禁行
#   free_zones:    [{center: [  5,0,0.1], size: [0.5,0.5,0.3]}] # 挖掉噪声/幻影障碍

# ② 编辑模式：Publish Point 划禁行/挖空，不同时添加航点
ros2 launch g1_nav3d nav3d.launch.py map:=$HOME/maps/xxx.yaml edit:=true
ros2 topic pub -1 /nav3d/edit_cmd std_msgs/String "data: free"   # block/free/undo/clear/save/list
```

面板编辑使用 `/nav3d/waypoint_draft`（`std_msgs/String` JSON，包含 `frame_id` 与
`waypoints`）；每点为 `position`、可为空的 `orientation`、可为空的 `audio` 文件路径。
原 `/nav3d/waypoints`（`nav_msgs/Path`）继续接收无音频的航点任务。
播放由 `g1_velocity_bridge/nav_waypoint_audio` 调用 G1 原厂音频 SDK；开始任务前校验文件，
到点后等待里程计速度和速度桥输出均停止。SDK 返回只表示接收成功，因此按 PCM 时长及缓冲余量等待播放结束。
播放错误、失联或取消均停止任务；`dry_run:=true` 同时禁止速度和音频的 SDK 调用。

编辑只写"记录文件"(`<map>_edits.yaml`), 不改静态地图; 规划节点通过
`/nav3d/blocked_zones`、`/nav3d/free_zones`(锁存 MarkerArray)实时接收, 和动态障碍层合并。
`test/test_layers3d.py` 锁住了语义: 半条走廊划禁行必须绕开且不穿区、整条划满必须判无解、
把 0.6 m 墙上半截挖掉后必须能踩过去、注入层不许改静态地图。

### 6.9 rosbag 回放(拿到 bag 后一条命令)

```bash
tools/replay_bag.sh --bag ~/bags/run1 --map ~/maps/xxx.yaml [--rate 1.0] [--no-rviz]
```

脚本会先 `ros2 bag info` 检查 bag 里有没有本包需要的输入(TF `map->nav_base` 或 `/Odometry`;
`/cloud_registered` 可选, 缺了自动关掉动态障碍层), 再用 `use_sim_time:=true` 起全套并回放,
最后把日志里的路径统计打出来。

## 7. 验证结果(本机实测)

* 语义测试 6/6 通过: 平地直行安全; 10 cm 坎**踩上去过**(路径 z 从 0.05 抬到 0.15);
  60 cm 墙**无解**; 净空 1.0 m 的矮空间 G1 **无解**而狗模型能过; 0.7 m 窄缝 G1 无解而狗能过;
  `preblocked` 与 `traversable` 不重叠(没有"顺墙爬")。
* 真实点云 `vln_fastlio_map.pcd`(57 775 点, 17×12×6.7 m, 0.1 m 体素): 可通行 3 621 体素,
  规划 9.83 m / 7 点 / 耗时 0.28 s / 水平离障 0.32 m。
* 在线链路: `nav3d_planner` 收到 `/goal_pose` 后 1 Hz 重规划并发布 `/nav3d/plan`,
  `nav3d_controller` 发出 `linear.x=0.3`、`angular.z=0.49`(静态 TF 下原地朝目标转, 符合预期)。

## 8. 已知限制(上机前要知道)

1. `step_up/step_down`、`foot_clearance`、`body_segments` 都是**按 G1 标称尺寸给的初值**,
   必须按实机步态实测标定(尤其是抬腿高度和手臂外扩), 标定方法: 用卷尺量 + 让 G1 原地踏步录像核对。
2. 脚部碰撞是"圆柱近似": 没有做真正的落脚点/摆动腿规划。它能表达"矮坎能踩过去",
   但不能保证每条腿的具体落脚点最优 —— 这是导航层, 不是步态层。
3. 动态障碍只按 `TTL` 过期(`dyn_ttl=3 s`), 没有做"射线清除"。
   `# ponytail: 动态障碍按 TTL 过期, 有漏检/残留风险, 需要时升级为射线清除 + 概率栅格`
4. 局部绕行在静态全局路线基础上进行，保留绕行接回点之后的路线；无法绕过时停车等待。
   没有障碍物速度预测，不能保证在人群中连续穿行。急停带/减速带仍然生效。
   **`controller.stale_plan_timeout` 一定要 ≥ 2×`planner.replan_period`**: 规划一次要多久,
   停车超时就得比它宽; 这条不满足就会"走走停停"(见第 13 节的实测: 1.0 s → 41% 停车)。
   换到更慢的机载计算机(Jetson)上时, 把 `replan_period` 调大到 2 s 并把
   `stale_plan_timeout` 跟着调到 ≥4 s。
5. 本机验证覆盖了规划/跟踪/可视化, **没有上真机**。上机前先按 6.3 跑测试, 再用
   `cmd_vel_topic:=/nav/cmd_vel_preview` 空跑一遍速度链。
6. 决策层的"能不能过"完全是几何+步高模型, 没有考虑动态稳定性(重心/落脚点)。
   15 cm 楼梯、15° 坡道这类**规则**地形没问题; 独木桥、S 弯桥这类窄面平衡行走,
   几何上会给出一条居中路径, 但真机能否走稳要由步态层保证 —— 规划层只负责给"走得通、
   不贴边、不踩空"的路。

## 9. 真实建图数据实测(本机已有数据的结论)

用 `~/slam&livox/ws_slam/maps/map1.pcd`(419 566 点, 127×168 m)和微信版 `map1.pcd`
(1 549 309 点, 145×231 m)实测, 两个对工程有影响的发现:

1. **FAST-LIO 的 PCD 地板很稀**: 整张图只有 8% 的格子有结构, 地板在 z≈1.1~1.3 m(ws 图) /
   z≈-3.3 m(密图), 直接按 0.1 m 支撑半径建层, 可通行区会碎成很多小块(最大连通块只 4 378 格)。
   两个解法都接好了:
   - `tools/build_map.py --floor-from-map <同源 2D 图 yaml> --floor-z <地板高>`:
     把 2D 图里"可走"的格子铺成 3D 地板。同一裁区实测 **可通行 21 833 → 35 945,
     最大连通块 4 378 → 31 613(7 倍)**, 路径从 36 m 变 55.8 m 贯通全区;
   - `tools/plan_preview.py --support 0.4`(在线改 `config/nav3d_g1.yaml` 的
     `robot.support_xy_radius`): 密图(1.55M 点)在 35×35 m 裁区跑出 32.4 m 路径。
2. **大图必须裁**: ws 图 0.2 m 分辨率全图 3 650 万格, 密图 4 956 万格。离线预览要
   `--crop`; 在线节点会在起终点周围自动裁(`region_margin` 12 m→30 m), 单次规划 0.8 s。
3. **图没有跟重力对齐**(`--level-map` 的由来): 对地面点分区取低位中位数拟平面,
   ws 图倾斜 **0.69°**(roll +0.46°, pitch -0.51°), 密图 **0.84°**; 但两张图的
   "分区地面高度"分布都很宽(找平后仍 -1.4~+3.3 m / -4.3~+4.5 m), 说明**还有多层或坡地**,
   不是单一平面能解决的。所以:
   - `--level-map` 给出 4x4 变换(存在地图 yaml 的 `meta.level_transform`), 把整图旋到地面水平,
     并把地面放到 z=0; 节点会自动用这个变换:**规划在找平系做, 话题/路径仍发在原 `map` 系**,
     上层和控制器不用改。
   - 同一裁区实测: 可通行 35 945 → **78 937** 体素, 最大连通块 31 613 → **69 204**(2.2 倍),
     在线出 **89.00 m / 16 点**路径(2.3 s)。
   - 多层/坡地场景仍要注意: 单一 `floor_z` 只在主楼层面成立, 分区地面高度(grid)要一起看。

RViz 实测(规划节点 + 静态 TF + 真实地图): 收到 `/goal_pose` 后 0.84 s 出 55.78 m / 4 点 /
离障 1.84 m 的 3D 路径, 见 `g1_nav3d_demo/rviz_real_map.png`。

## 10. 带真值的复杂地形测试集(推荐先跑这个)

```bash
/usr/bin/python3 tools/make_test_scenes.py            # 生成地图 + 报告图
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_scenes3d.py   # 断言: 该通的通、该拦的拦
```

12 个场景, 每个都有真值(该通/该拦 + 高度/绕行/净空判据), 地图落在 `~/maps/test_scenes/*.yaml`,
可以直接 `ros2 run g1_nav3d nav3d_planner --ros-args -p map_file:=.../11_slalom.yaml` 上机前试:

| 场景 | 真值 | 实测 |
|---|---|---|
| 01 平地走廊 | 通, 高度不变 | 10.00 m, z 0.05, 离障 3.20 |
| 02 10 cm 坎 | 通, 要踩上去 | 10.00 m, **z 抬到 0.15** |
| 03 60 cm 墙 | **拦** | 无解 ✅ |
| 04 4 级 15 cm 楼梯 | 通, 逐级上 | 10.10 m, **z 到 0.65** |
| 05 3 级 30 cm 楼梯 | **拦**(超步高) | 无解 ✅ |
| 06 0.6 m 坡道 | 通, 走上去 | 10.06 m, z 到 0.75 |
| 07 10 cm 浅坑 | 通 | 10.00 m, z 不变 |
| 08 40 cm 深坑 | **拦**(下去上不来) | 无解 ✅ |
| 09 0.7 m 窄缝 | **拦**(机体 0.74 m) | 无解 ✅ |
| 10 1.0 m 矮天花板 | **拦**(G1 高 1.35 m) | 无解 ✅ |
| 11 两道错位墙 | 通, 必须有明显绕行 | 15.48 m, **直线比 1.48** |
| 12 0.8 m 高台 + 侧楼梯 | 通, 只能走楼梯 | 10.02 m, **z 到 0.85**, 直线比 1.18 |

这套测试当场抓出两个**必须改的模型问题**(已修):

1. **人型迈步的水平够得着距离**: 腿的碰撞半径让机器人必须站在离台阶 0.3~0.4 m 处, 而 A* 原来只允许
   横移一格 → 0.15 m 以上的台阶全部"看得见上不去"。加了 `robot.step_reach`(默认 0.5 m,
   抬腿迈步的水平距离, 按实机标定), 只有 `dz≠0` 的移动才用这个大够得着范围。
2. **腿和躯干要分开**: 小腿圆柱半径从 0.20 收到 0.12(脚窄、腿细), 躯干/手臂仍是 0.32;
   否则楼梯踏面(进深 0.3 m)会被相邻踢面判定为碰撞, 正常楼梯走不了。

另外台阶能力是**按体素量化**的(`round(step_up/res)`), 所以 `res` 要选得比步高小一档
(0.1 m 体素配 0.15 m 步高 → 允许 0.2 m, 有 ±0.05 m 误差); 上真机前用实机台阶标定这组数。

### 10.1 边缘/悬崖安全距离(`edge_margin`)

第一版规划器只惩罚"贴墙", 不惩罚"贴着落差走" —— 12 号场景里路径**贴着楼梯边沿**过去,
真机上就是踩空摔下去。现在加了判据: **落脚点水平 `edge_margin`(默认 0.25 m)内不允许有
超过下台阶能力的落差**; 更高的台阶/墙不算(那是踢面), 身后低一级的踏步也不算(正常下楼),
只有真的踩空/掉下去才否决。实现是"地面支撑 mask 在水平方向按 edge_margin 腐蚀"。

12 号场景实测(楼梯宽 y 0.20~1.40 m):

| | 楼梯段路径 y | 离楼梯边最近 |
|---|---|---|
| `edge_margin = 0`(旧) | 1.35 | **0.05 m** ← 贴沿走 |
| `edge_margin = 0.25`(现) | 1.15 | **0.25 m** |

这条已经写成断言锁住(`test_scenes3d.py` 里 `xy_keep`: 楼梯段 y∈[0.42,1.18], 平台段 y∈[0.22,3.78]),
以后改参数把路径推回边上会直接测试失败。注意: 点云稀疏/地板有洞的图上, 这条会让可通行区明显缩小
(脚底下没观测到地面就不许站), 属于**要的保守**; 真要放宽就调小 `edge_margin`。

### 10.2 走中间而不是贴边(`clear_weight` / `edge_weight`)

只有 `edge_margin`(硬约束)不够: A* 走最短, 仍会贴着"可行带的边界"走。要真的走中间, 得**给代价**:

* `edge_weight` / `edge_band`: 离"落差/悬空"越近代价越高;
* `clear_weight` / `clear_band`: **净空代价** —— 离"不可通行区(墙/落差)"越近代价越高, 走廊/楼梯/
  门洞里自然走中间。注意距离要**逐层做 2D 距离**(`distance_transform_edt(traversable[:, :, z])`),
  用 3D 距离会被上下层稀释, 一点效果都没有(踩过这个坑)。

12 号场景实测(楼梯宽 1.2 m, 中心 y=0.80 m):

| 配置 | 上台阶阶段路径 y | 说明 |
|---|---|---|
| 只有 `edge_margin=0` | 1.35 | 贴沿 0.05 m |
| `edge_margin=0.25` | 1.15 | 硬约束, 仍然贴可行带边界 |
| `edge_margin=0.40` + `edge_weight=1.0` | 1.05 | 落差判据被楼梯宽度/前后台阶稀释, 几乎没有梯度 |
| `clear_weight=1.5`, `clear_band=2.0` | 1.35, 0.85 | 高处居中, **但刚上台阶那一步还是贴沿** |
| **`clear_band=0.8`(当前默认)** | **0.85, 0.85** | **入口即在楼梯中线, 全程居中** |

两个关键点(都踩过坑):
1. 净空距离必须**逐层做 2D 距离**; 用 3D 距离会被上下层稀释, 完全无效。
2. 带宽要**小于结构宽度**: 1.2 m 宽的楼梯用 2 m 带宽时, 整条踏步都被算成"高代价", 梯度被压平;
   收到 0.8 m 后, "中间(d≈0.3)比边沿(d≈0.1)便宜"才拉开, 入口那一步也跟着居中。

路径 10.02 → 10.22 m(多出来的是"走中间"的代价, 值)。三套断言同时成立:
高处台阶 y∈[0.42,1.18]、平台 y∈[0.22,3.78]、以及"该通/该拦"的真值。

## 11. 复盘修复记录(导航部分, 定位/建图未动)

| # | 问题(复盘发现) | 修法 | 验证 |
|---|---|---|---|
| 1 | `velocity_smoother` 没进 lifecycle manager → 速度链断在中间, 机器人不动 | launch 里加 `lifecycle_manager`(node_names=[velocity_smoother]) | `ros2 lifecycle get /velocity_smoother` = **active**;`/nav/cmd_vel_smoothed` 能收到指令 |
| 2 | `simplify` 只查"占据体素", 不查机体净空 → 简化出的直线斜切踢面 | 改用 `_seg_ok`(可通行体素)检查;**并修了一个真 bug**: `_seg_ok` 用 `floor(世界坐标/res)` 算下标 = 假定原点在 (0,0,0), 原点非零时整段检查错位 | 全程 69 个路点 **0 个**落在不可通行体素上 |
| 3 | 远目标 ROI 变整张图 → 单次 6.5 s / 峰值 525 MB | 加 `max_plan_distance`(默认 30 m)滚动窗口 | 190 m 外目标: 只规划 30.35 m, **0.80 s** |
| 4 | 动态障碍逐点写 dict(5 万点 30 ms + Python 循环);静态网格每 5 s 白重建(345 ms) | 改 numpy 数组 + 向量化去重/过期;网格只在机器人移动 ≥1 m 时重建 | 见代码注释与计时 |
| 5 | 控制器: 最近点全局最小(路径自交会吸错)、无终点朝向、前方有障碍不停 | 最近点**单调推进**、终点**原地对齐朝向**、前方 0.2~0.9 m 有障碍**急停**;另加**台阶减速** | 端到端: 出 vx=0.105 并被 smoother 转发 |
| 6 | 集成测试没跑通;测试缺"路点安全"不变量 | `test_ros_pipeline.py` 跑通(14 点 / 30.35 m);`test_scenes3d.py` 增加**坏路点=0**断言 | 12/12 + 6/6 + 集成测试 1 passed |
| 7 | 控制器 `stale_plan_timeout=1.0 s` < 单次规划耗时(~1.1 s) → 每次都被判"路径超时", **41% 的时间在停车**, 平均速度只有 0.155 m/s | 改成 3.0 s, 并在配置里写明"必须 ≥ 2×`planner.replan_period`" | 60 m 闭环: 平均 **0.285 m/s**(上限 0.30), 连续实测 vx 稳定 0.2999 |
| 8 | 写 OctoMap `.bt` 时子节点序号写反(x/z 互换) → 别的工具读出来坐标差一个轴 | 按 octomap 源码 `OcTreeKey::computeChildIdx` 改成 bit0=x、bit1=y、bit2=z(读写两侧都改) | `bt2vrml` 读本包 .bt 的两个体素坐标与真值**逐位一致**;`edit_octree` 重写后 `size=23` 与本包写的一致 |
| 9 | `.world` 栅格化写成 `sub.reshape(-1)[m]=1` —— 非连续视图 reshape 会**拷贝**, 几何体一个都没写进去(只剩地板) | 改布尔掩码直接写 `sub[m.reshape(sub.shape)]=1` | 样例场景地面以上从 0 → **8166 格**, 墙外到墙内正确判无解 |
| 10 | 导入 `.world` 时 `<plane>` 地板贴在栅格底部, 不在 z=0 | 以平面自身高度为地板**上表面**向下铺厚度 | 房间内起点 z=0.05(而不是 -0.15) |
| 11 | 读 OctoMap 时体素边界正好落在格线上, `ceil(1.0000000000000009)=2` → 每个体素膨胀成 2×2×2 | 边界计算加 1e-6 容差并保证 `b≥a+1` | 往返体素世界坐标集合**完全一致**(29536 格) |
| 12 | 地图没有格式版本/一致性检查, 手改/半途写入的 npz 会被当成好图用 | 写 `format_version=2`, 载入时校验 yaml 的 shape/res/origin 与 npz 一致, 版本更新则明确报错 | `test_io3d.py` + 载入真实地图通过 |
| 13 | 多层/上下层担心被 `preblocked` 启发式判死(从阿杰那套继承来的) | 复核后发现"遇到下一层占据就复位"的规则本来就是对的, 于是**用真两层场景把它锁住**(13/14 号场景) | 上二层只能走坡道 ✓;二层楼道不挡下面一层 ✓ |
| 14 | **RViz/操作员端后连上来时地图一片空白**: 静态体素图只在"机器人移动≥1 m"时才发, 后连的 RViz(挥发性订阅)收不到锁存消息就一直没图 | 画好的 MarkerArray 缓存起来, 没移动时也每 ~10 s 重发一次 | 新开 RViz 30 s 内看到地图(截图见 `g1_nav3d_demo/rviz_course_full.png`) |
| 15 | `/nav3d/blocked_zones`、`/nav3d/edit_cmd` 只订了 `TRANSIENT_LOCAL`, 用文档里写的 `ros2 topic pub`(默认 volatile)发**收不到**, 划了禁行不生效 | 同一话题同时订 volatile + 锁存两种 QoS | `test_ros_pipeline` 的禁行区用例由"划了不生效"变通过 |
| 16 | 测试自己起的节点没独立进程组, `killpg` 把 pytest 自己杀了; 上次残留节点还会用它锁存的 `/nav3d/goal` 污染下一次 | 子进程 `start_new_session=True`, 只杀自己的进程组, 并在用例开头清残留 | `pytest test/test_ros_pipeline.py` 2 passed, 跑完无残留进程 |
| 17 | **RViz 里室内地图把天花板画成了地面**(用户发现): 表面网格取"每列最高占据", 有天花板的图必然画成天花板 | 只画"每列最低占据之上 `mesh_band`(默认 1.6 m)"范围内的最高面 | 真图 `map1.pcd`(天花板在 z≈1.0、地面在 z≈-1.05)重开后显示的是地面+家具 |
| 18 | 自动"找平"在**地面观测很稀**的图上会失灵: `map1.pcd` 的地面点少、乱点垂到 z=-10, 拟合只找到 18 个内点, 把 z=0 放到了地面下方 2.2 m | 增加 `--flip-z`(z 轴朝下时翻正)和显式的 `--floor-z`, 不再依赖自动拟合 | 显式 `--floor-z -1.05` 后: 可通行 331 185 体素, 路径高度 -0.90 m(正好在地面上 0.15 m), 离障 0.57 m |
| 19 | **导出的 OctoMap 只有"占据"**, 没有"自由" —— 下游拿到的是点云式的两态地图, 不是三态占用体积(用户发现) | `to_octomap(free=...)` 写 `10` 自由叶; 新增 `free_mask_from_map()` + `--octomap-free-height`, 并支持多层剪枝计数 | 真图: 占据叶 767 688(6 167 m³) + 自由叶 447 748(15 948 m³), 同文件 475 KB; octomap 的 `edit_octree` 重写后**逐字节一致** |
| 20 | **2D 图的 y 方向读反了**(用户那张 `map1.pgm` 是"行 0 = 最小 y", 不是 ROS 标准): 铺地板/自由空间在 y 上镜像 | 新增 `detect_map2d_y_flip()`(拿点云切片对黑格, 8% vs 96% 一眼判出) + `--map2d-y auto/standard/flipped` | 真图自动判出 `flip_y=True`; 回归测试造两张不同行序的图都能认出来 |
| 21 | **"可走范围"被 2D 图放大**: 2D 图 99.4% 全白(0% 未知) → 可走 12 484 m², 而点云实际只覆盖 1 741 m²(8%) | 新增 `--floor-only-observed R`: 地板只铺在"点云看过 + 膨胀 R 米"内 | 三档对比: 12 484 / 6 545(+3 m) / 8 394 m²(+5 m), 绿色形状就是实际扫过的区域 |
| 22 | **滚动窗口的临时目标落在墙里 → 死锁**: 目标 107 m 外时, 临时目标取"直线前方 30 m", 那个点可能在墙里/别的房间, 于是判"不连通"、发空路径、机器人停死(**真厂房实测 860 s 一动不动**, 96% 零速) | 加**回退阶梯**: 30 m 不通行就 18 → 10.5 → 6 m, 只要能挪动就一定能规划出一小段; 并打印"回退到几米" | 同样的真图路线重新跑: 一开始就出 32 m 路径并持续推进 |
| 23 | **只有"急停"没有"局部避障层"**: 人/叉车走到前面时, 之前是简单地停(而且停一下马上又想走, 抖) | 控制器分三档: 急停带 0.55 m / 减速带 1.2 m / **恢复滞环 0.5 s**; 刚被挡住时**立刻发 `/nav3d/replan_request`** 让规划器马上重算(不用等 1 s 周期) | `tools/sim_loop.py --phantom X Y R T0 T1` 会放一个"会动的假人"挡路, 门限检查"没撞上 + 期间确实停住" |

**这一轮"真厂房闭环仿真"又抓出 5 个只有真图才会暴露的 bug**(合成赛道上都正常):

| # | 现象 | 原因 | 修法 | 验证 |
|---|---|---|---|---|
| 24 | 滚窗下机器人**来回晃**(一会儿往前一会儿往回) | 控制器只在 `idx >= len(新路径)` 时才重置进度; 滚动窗口的新路径可能比旧的短, `idx` 卡在末尾 → 前视点跑到身后 | 每条新路径一律 `idx = 0`(新路径都是从机器人当前位置起步的) | 真图 112.5 m 路程, 横向偏差 p95 0.12 m |
| 25 | 假人走开后机器人**一直停着不动** | 障碍点云一停发, 控制器就永远以为障碍还在 | 加 `obstacle_timeout`(默认 1 s): 超时报警并按"无障碍"处理(上游有 `velocity_gate` 兜底); 仿真改成**没障碍也发一帧空点云**(真雷达就是这样) | 假人测试: 停住等 → 人走开 → 继续走到目标 ✓ |
| 26 | 回退阶梯写了等于没写 | 从 `(1.0, 0.6, 0.35, 0.2)` 里过滤"比 start 小的档", `start=1.0` 时后面全被滤掉, 只剩一个候选 | 固定用 `(0.6, 0.35, 0.2)` 当递减档 | 真图触发回退 37 次, 每次都能继续走 |
| 27 | 目标比 `max_plan_distance` 近时**只试真实目标** → 目标在另一个连通块时死锁 | 只有"远目标"才走阶梯 | 不管多远都**永远给递减阶梯**(1.0→0.6→0.35→0.2), 并记住上次成功的档避免目标抖 | 真图: 之前卡在 (-29.7,-21.4) 不动, 现在越过并走到 (-28.4,-38.7) |
| 28 | 规划器报"起点附近没有可通行体素"后死锁 | 仿真 TF 的 z 取成"该列最高占据"(货架顶 1.13 m), 规划器按这个 z 裁 ROI, 把地面那层切掉了 | 规划器加 `ground_z()`: 把位姿 z 吸附到**最靠近的那段地面**; 仿真改成取"最低连续占据段的顶面" | 修复前 380 s 不动, 修复后正常推进 |

**关键建模结论(这次复盘最重要的收获)**: 对腿式机器人, 路径的**安全不变量是"每个路点都是安全落脚点"**, 而不是"路点之间的直线可走" —— 台阶必须由步态抬腿越过, 硬要求直线可走会把所有台阶判成不可通行。因此邻域规则定为:

* **平地(dz=0)只走紧邻 8 格** —— 长距离"跳"会跨过窄障碍/窄缝(中间格没检查);
* **上下台阶(dz≠0)才允许抬到 `step_reach` 那么远**, 这是抬腿动作, 中间的遮挡由步态越过。

**规则类障碍**(几何上能从旁边绕/从中间直穿, 但比赛判"必须过"): 绕桩、独木桥、S 弯桥 —— 用任务约束强制, `tools/plan_full_course.py` 里给了两种做法(必经点 / 两侧禁行)与对比。

## 12. 对照: 阿杰(jie_3d_nav)那六项功能, 本包做到什么程度

| 阿杰的功能 | 本包对应 | 状态 |
|---|---|---|
| 把 PCD 点云地图导入为 OctoMap | `tools/build_map.py` PCD→体素, `--to-octomap` 导出标准 `.bt` | ✅ 做了, **且双向**(`--from-octomap` 能读回来) |
| 把 ROS 2D 栅格地图导入为 3D OctoMap | `tools/build_map.py --from-2d-map`(地板+竖墙), 也可 `--floor-from-map` 给稀疏点云补地板 | ✅ 做了(桌面 `map1/map2.pgm` 实测过) |
| 把 Gazebo `.world`/`.sdf` 场景转成 OctoMap | `tools/import_world.py`(纯 XML+NumPy, 不需要 Gazebo/SDFormat) | ✅ 做了, 带 `test/fixtures/mini.world` 回归 |
| 保存/加载 OctoMap 地图包 | 原生 `.npz`+`.yaml`(带格式版本号与一致性校验) + 标准 `.bt` 存取 | ✅ 做了(两套格式都能存能读) |
| Qt/VTK GUI 查看和编辑 OctoMap 栅格 | **不做 Qt/VTK**, 改成 RViz 里 `Publish Point` 直接划(`nav3d_map_edit`) + 网页查看器 | ✅ 功能等价(查看+编辑), 少一个装不上的依赖 |
| 网页查看 OctoMap、选起终点、路径规划 | `tools/web_viewer.py` + `web/index.html` | ✅ 做了(零依赖, 不用 rosbridge) |

**为什么不做 Qt/VTK 那一套**: 本包里 QT/VTK/Open3D 在 Jetson 上要么装不上、要么和 ROS 的
Qt 插件打架; 而"划禁行区/擦噪声/看点云"这三件事用 RViz 的 Publish Point + Marker 已经能做,
网页版还额外提供不装 ROS 也能看的入口。阿杰那边用 Qt 是因为他在 PC 上做狗的项目, 部署形态不同。

## 13. 性能与跟踪质量(可回归的合同)

### 13.1 换到机载计算机(Jetson)怎么调

本机(笔记本)实测: 30 m 滚动窗口一次规划 **0.4~1.2 s**、地图载入几秒、控制器 20 Hz。
Jetson Orin 单核大约慢 2~3 倍, 按下面这张表配(**先量一次再定**):

```bash
# 在机器人上量一次单次规划耗时
ros2 topic pub -1 /goal_pose geometry_msgs/msg/PoseStamped '{header: {frame_id: "map"},
  pose: {position: {x: 20.0, y: 0.0, z: 0.3}, orientation: {w: 1.0}}}'
grep 耗时 ~/.ros/log/latest/nav3d_planner*.log | tail -5
```

| 单次规划耗时 | `planner.replan_period` | `controller.stale_plan_timeout` | 说明 |
|---|---|---|---|
| ≤0.5 s | 1.0 | 3.0 | 默认, 笔记本就是这个档 |
| 1~2 s | 2.0 | 4.5 | 把 `max_plan_distance` 从 30 降到 20 也能救 |
| 2~4 s | 3.0 | 7.0 | 再大就把 `max_nodes` 降下来, 或把地图 `res` 加到 0.25 |
| >4 s | — | — | 别硬跑: 先降 `res` / 缩小窗口, 否则"走走停停" |

两条硬规矩:

1. **`stale_plan_timeout` 必须 ≥ 2×`replan_period`** —— 不然"上一次规划还在算"就被判超时,
   实测会变成 41% 的时间在停车(第 13 节)。
2. **`max_plan_distance` 是耗时/内存的总闸**: 190 m 外目标 + 整图 ROI 曾经 6.5 s / 525 MB,
   收到 30 m 后 0.8 s。Jetson 上从 20 m 起步, 不够再加。

另外可以在机器人上开日志确认内存: `ros2 run g1_nav3d nav3d_planner` 启动时打印的
`VoxelMap(...)` 里带 MB 数; 地图 `res` 每降一档, 内存是**立方**增长的。

`tools/sim_loop.py` 现在是**闭环仿真 + 质量门限**: 假机器人积分 `/nav/cmd_vel_raw`、
广播 TF, 规划/控制真跑, 结束按阈值判 PASS/FAIL, 并写出 `*_traj.csv` / `*_report.json`。

```bash
ros2 run g1_nav3d nav3d_planner --ros-args -p map_file:=$HOME/maps/course_200m.yaml -p dynamic_obstacles:=false
ros2 run g1_nav3d nav3d_controller
/usr/bin/python3 -u tools/sim_loop.py --start 2 0 --goal 60 0 --out /tmp/sim60
```

单机实测(200 m 赛道, res 0.1 m, 本机 CPU):

| 指标 | 实测 | 门限(`sim_loop.py` 默认) |
|---|---|---|
| 单次规划耗时(30 m 滚动窗口) | 0.26~1.16 s | — |
| 起始点附近(近距离)规划 | 0.26 s | — |
| 规划节点内存(190 m 外目标, 修 ROI 前) | 525 MB → 现在 **30 m 窗口** | — |
| 控制器输出速率 | 20 Hz(实测连续 0.30 m/s 不抖) | — |
| 闭环 **60 m 段**(台阶 + 绕桩) | 224.6 s 走完 58 m, 平均 vx **0.261 m/s**, 零指令 **2%**, 到点误差 0.35 m | — |
| 闭环 **全程 200 m**(7 个障碍全过) | 796.4 s 走完 196 m, 平均 vx **0.247 m/s**, 零指令 **0.5%**, 到点误差 0.35 m | — |
| 全程跟踪横向偏差(点到路径折线) | 均值 **0.09 m**, p95 **0.23 m**, 只有启动瞬间(<2 s)因旧目标残留有一次 10 m | 均值 ≤ 0.25 m, p95 ≤ 0.45 m |
| 全程最大速度 / 角速度 | 0.30 m/s / \|w\| p95 0.39 rad/s | — |
| 到点误差 | 0.35 m | ≤ 0.35 m |

全程 200 m 闭环的轨迹/明细: `sim_loop --start 2 0 --goal 198 0 --out /tmp/full` → `full_traj.csv`
(t, x, y, cmd_v, w, cross) + `full_report.json`(含门限判定 `pass: true`)。
沿赛道 39822 步的横向偏差几乎全程 <0.2 m, 过台阶/斜坡时会自动减速(在螺旋台阶处实测
降到 0.14 m/s), 这些都是"该慢就慢"的设计行为, 不是抖动。

**这里抓到过一个真 bug(值得记住)**: 控制器原来把"路径超过 `stale_plan_timeout=1.0 s` 没更新"
当成失效停车, 而 200 m 赛道上规划一次要 ~1.1 s、重规划周期又是 1.0 s —— 于是每次都在
"上一次规划还在算"的时候被判超时, 实测 **41% 的时间在停车、平均速度只有 0.155 m/s**。
现在 `stale_plan_timeout=3.0`(要求 ≥ 2×`replan_period`), 平均速度回到 0.285 m/s。

工具链自检(都是不需要机器人、不需要 ROS 就能跑的):

```bash
cd ~/g1_nav_ws/src/g1_nav3d
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_scenes3d.py    # 14 个带真值场景
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_layers3d.py    # 禁行/挖空注入层
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_io3d.py        # OctoMap + .world 导入 + 2D 图 y 方向
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_tools3d.py     # 窄道体检/标定/格栅/OctoMap 点云/网页
PYTHONNOUSERSITE=1 /usr/bin/python3 test/test_planner3d.py   # 6 项语义
G1_NAV3D_TEST_MAP=~/maps/xxx.yaml PYTHONNOUSERSITE=1 /usr/bin/python3 -m pytest test/test_ros_pipeline.py -s
#   ← 不设 G1_NAV3D_TEST_MAP 也行: 会自动造一张 20×3 m 平地走廊当测试图
```
