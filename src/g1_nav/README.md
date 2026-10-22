# G1 navigation for ROS 2 Humble

本包放在 `nav_ws/src/g1_nav`，接入现有 FAST-LIO + FAST-LIO-LOCALIZATION。
目前实现的是平地二维导航，使用三维点云定位和高度筛选后的实时障碍物。
它不包含楼梯落脚点规划、全身平衡控制或任意三维空间路径规划。

## 模块

| 功能 | 实现 |
|---|---|
| 全局规划 `nav_aplanner` | `planner_server` 中的 NavFn A* 插件 ID；不是另写一份 A* |
| 路径平滑 | Humble SimpleSmoother；行为树通过 SmoothPath 调用并检查碰撞 |
| 局部规划、避障 | Humble MPPI，20 Hz，800 条候选、40 个预测步、预测 2 秒 |
| 全局避障 | map 静态层 + 实时点云障碍物层 + 膨胀层；1 Hz 重规划 |
| 局部避障 | camera_init 下 6×6 m 滚动代价地图 + MPPI footprint 碰撞评分 |
| 恢复 | 上下文清图；系统级清图、等待 3 秒、后退 0.15 m、旋转 0.5 rad |
| 速度平滑 | VelocitySmoother，OPEN_LOOP，加减速限制 |
| 失效停止 | 最终 velocity_gate 检查命令、里程计、点云、最近成功 ICP 的接收时间 |
| 可视化 | map、PCD、ICP 点云、实时障碍物、全局/平滑路径、局部 costmap，Orbit 视角 |

MPPI 通过采样速度序列、预测运动、根据障碍物和路径评分来不断更新控制；TEB 优化位姿和时间间隔。
选 MPPI 的依据是 Humble 已有 Nav2 插件、接口和维护集中在 Nav2，可以直接加载。没有声称其在 G1 实测优于 TEB；计算耗时、窄门通过能力和跟踪效果仍须实机验证。
默认使用 DiffDrive 运动模型表示“前后移动 + 原地转向”，不表示 G1 有轮子。横移目前关闭；若改 Omni，须同步修改 gate、velocity_smoother、SDK 接口和限速，不能只改一项。
它们都不会仅凭无速度的 costmap 自动预测行人的真实未来轨迹；本版对实时障碍物滚动反应。

## TF 与数据

```text
map                         ← 现有 ICP fusion 提供全局修正
 └─ camera_init             ← Nav2 将其用作 odom frame
     ├─ body                ← FAST-LIO 原始 3D TF
     └─ nav_base            ← 本包：去 roll/pitch 的虚拟导航机体
         └─ nav_sensor      ← IMU 原点、直立轴；提供正确的点云射线原点
```

不启动第二个 map→odom 发布者。不要同时启动 ws_slam 的导航、AMCL、scan_map_snap、静态 odom→camera_init 等旧 TF 链。
机器人导航位置由 TF 的 map→camera_init→nav_base 得到；MPPI 的速度反馈来自 `/nav/odom`。
`/localization` 保留用于查看三维全局位姿。当前 FAST-LIO `/Odometry` 未填 twist，adapter 从连续位姿按传感器时间差估计机体坐标下速度；不把全局 ICP 跳变差分成速度。

`nav_adapter` 同步 `/cloud_registered` 与 `/Odometry`，校验 frame，应用倒置 IMU 到直立机体的外参，输出 `/nav/odom` 与 `/nav/obstacles`。
点云按完整位姿变换到 nav_sensor 再进行高度过滤，不只修改 frame_id。
默认 nav_base 原点与 IMU 重合，作为二维 footprint 中心；`body_to_base_xyz` 可校准中心偏移（使用原始 body 坐标）。nav_base 的 z 跟随估计高度，roll/pitch 投影为 0；保留 3D TF 分支供显示。

Unitree 传感器时钟曾比 PC 慢约 22 秒。`stamp_mode: receipt` 将**同步后的导航副本**和导航 TF 使用同一个接收时间，不改源话题。
这样不会混用源旧 TF；它假定实时传输延迟小。它不是时钟同步，也不能识别持续送达的积压数据；正式运行应校准时钟。时间已统一时可改 `sensor`。

速度链：

```text
controller_server / behavior_server
  → /nav/cmd_vel_raw → velocity_smoother
  → /nav/cmd_vel_smoothed → velocity_gate
  → /cmd_vel → 现有 G1 SDK 速度桥 → G1
```

本包不重复实现 G1 SDK 桥，也不自动切换机器人运动模式。现有桥只订阅最终 `/cmd_vel`；硬件桥自身也需要命令接收超时停止，以覆盖本包进程退出。
可以用 `cmd_vel_topic:=/nav/cmd_vel_preview` 将输出送到检查话题。控制和恢复动作都走同一个 gate。

gate：命令超过 0.4 秒、里程计/点云超过 0.6 秒、成功 ICP 超过 6 秒即持续输出零速度；重新点 initialpose 后等待新的成功修正。
`/nav/healthy` 表示当前能否放行（包括命令是否新鲜），不等同于定位概率或定位误差。
gate 以单调时钟做 watchdog，不会因 ROS 时间暂停继续放行。定位失效时 BT 可能继续重试直到耗尽次数，但恢复速度同样会被拦截；本版不自动寻找新的全局初始位姿。

## 安装和编译

在安装 ROS2 Humble 的机器执行；这部分需要 sudo 权限：

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-mppi-controller ros-humble-nav2-smoother \
  ros-humble-nav2-velocity-smoother ros-humble-sensor-msgs-py \
  ros-humble-message-filters python3-numpy python3-scipy python3-yaml
source /opt/ros/humble/setup.bash
cd ~/nav_ws
PYTHONNOUSERSITE=1 colcon build --packages-select g1_nav \
  --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## 启动

需要已有 **2D 占据地图 YAML + PGM/PNG**，坐标须与当前倒置修正后的 PCD 完全对齐。
PCD 不能直接传给 map_server；可用本包 pcd_to_map 生成 PGM+YAML。
仅将观测到地面的格子当作自由空间；没有地面或障碍观测的格子保留未知。
global_map 点云显示成功不代表导航占据地图已经准备好。

已有 localization 正常运行时，只启动导航：

```bash
source /opt/ros/humble/setup.bash
source ~/nav_ws/install/setup.bash
ros2 launch g1_nav navigation.launch.py \
  map:=/绝对路径/与PCD对齐的地图.yaml rviz:=true
```

也可以一次启动传感器、FAST-LIO、ICP 和导航（不要与已有定位进程重复）：

```bash
source ~/nav_ws/localization_env.sh
ros2 launch g1_nav bringup.launch.py \
  pcd:=/home/unitree/nav_ws/src/FAST_LIO/PCD/scans.pcd \
  map:=/绝对路径/与PCD对齐的地图.yaml network_interface:=eth0 rviz:=true
```

RViz 先用 2D Pose Estimate 获得成功 ICP，再使用 Nav2 Goal 工具发送导航目标。
还支持 `/navigate_through_poses` 多点动作，使用独立的 Humble BT XML。
launch 在正常运行前需要 map→camera_init 出现；首次未定位期间可能输出等待 TF 日志。

最先校准 `config/nav2.yaml` 的：
- `body_to_upright_rpy`、`body_to_base_xyz`：真实前向与导航中心；G1 倒置默认 roll=pi。
- `min_height/max_height`：相对 IMU 的障碍高度，当前假定地面约 -1.25 m，保留 [-1.0, 0.5] m；不适用于台阶/负障碍。
- 两个 costmap 的 footprint：当前为 0.6×0.6 m 的初始模型，须覆盖身体/手臂及步态占用。
- MPPI、smoother 和 gate 的速度/加速度：当前最大前向 0.3 m/s，角速度 0.6 rad/s。

点云障碍层的清除依赖新射线观测；遮挡区障碍可能保留，全局 ICP 大修正后旧障碍也可能残留。可以调用清除 costmap 服务重新观测。
global obstacle layer 只更新传感器能观察到的区域，不会感知地图另一端的临时障碍。

## 验证

```bash
source /opt/ros/humble/setup.bash
cd ~/nav_ws
export PYTHONPATH="$PWD/src/g1_nav:$PYTHONPATH"
PYTHONNOUSERSITE=1 /usr/bin/python3 -m unittest discover \
  -s src/g1_nav/test -p test_geometry.py -v
ROS_DOMAIN_ID=188 ROS_LOG_DIR=/tmp/g1-nav-test PYTHONNOUSERSITE=1 \
  /usr/bin/python3 -m unittest discover \
  -s src/g1_nav/test -p test_ros_pipeline.py -v
```

第二项使用隔离 DDS domain，检查真实 ROS 消息传输、22 秒时钟偏差、倒置外参、地面过滤、速度输出和失效停止。
还需在安装 Nav2 的目标机验证生命周期激活、Nav2 插件加载、规划/平滑动作、MPPI 运行周期和最终 SDK 桥。

## 三维导航技术选择

1. [Nav2 Humble MPPI](https://github.com/ros-navigation/navigation2/tree/humble/nav2_mppi_controller)：本包选用；适用于平地导航，三维点云可作为障碍来源，轨迹仍为 x/y/yaw。
2. [Mesh Navigation](https://github.com/naturerobots/mesh_navigation)：三维三角网格上的地表导航，项目声明支持 Humble/Jazzy；可表达坡面、崎岖地形，比简单二维栅格适合室外地表。需要 mesh 地图、可通行代价及自己的控制接口，不能只把 PCD 传给当前 NavFn。
3. [elevation_mapping_ros2](https://github.com/norlab-ulaval/elevation_mapping_ros2)：机器人周围高程地图，是地形感知组件；需要再接坡度/粗糙度/台阶通行性计算和规划器，不能单独完成导航。

对于 G1 上楼梯，地形规划之外还需落脚点/步态或已有楼梯运动控制器。三维定位成功、看见台阶、规划出三维曲线，都不等于机器人具备执行该动作的能力。

来源还包括 [Nav2 Humble 配置](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml)、[Humble 行为树](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)。
本包使用 Humble SimpleSmoother，前文提到的 Savitzky-Golay 不能假定 Humble 已安装。

## PCD 转导航地图（离线）

在 PC2 编译安装本包后，使用定位虚拟环境中已有的 Open3D：

```bash
source ~/nav_ws/localization_env.sh
python -m g1_nav.pcd_map \
  ~/nav_ws/src/FAST_LIO/PCD/scans.pcd \
  --output ~/nav_ws/maps/scans \
  --resolution 0.05 --floor-z -1.25 \
  --floor-tolerance 0.12 \
  --obstacle-min-height 0.20 --obstacle-max-height 1.8
```

使用 `python -m` 是为了选择虚拟环境解释器；若用 `ros2 run g1_nav pcd_to_map`，则系统 Python 也须能 import Open3D。
输出 `scans.pgm`（黑=障碍、白=观测到地面、灰=未知）、`scans.yaml`（map_server）、`scans.json`（源路径、参数、origin、格子统计）。
默认禁止覆盖；需要覆盖时显式加 `--overwrite`。源 PCD 始终只读，不重复倒置，也不平移。

`floor_z` 是 PCD 中地面的实际 z，默认 -1.25 m 仅依据当前地图先前的观察，生成后必须查看地面分割是否正确。
障碍高度是**高于地面**的高度：默认保留 z∈[-1.05, 0.55] m 的障碍。
图像行顺序转换不改变世界 XY；YAML 的 origin 记录图像左下角世界坐标。
障碍点覆盖同格的地面点，不做自动洞填充或把整张空白区域标为自由。稀疏地面会留下未知格；可以适当增大分辨率，但不能据此假设楼梯、坑洞可通行。
这是单层平地投影，多楼层/坡地不能用一个固定 floor_z 正确表达。
Open3D 支持常见 ASCII、binary、binary_compressed PCD；加载仍需容纳完整点云，栅格累积按块进行，并限制最大格子数。

## 与 g1_3d_nav_ros2 的对照

本次参考目录 API 的 main SHA：`958b47c9fc1731f457a99df65fa6667bc2a7b51c`；具体源码读取自 main。
已读取 README、tools/mapping/grid_accumulator.py、botbrain/src/g1_pkg/config/nav2_params.yaml、tools/nav/nav2_launch.sh 和 global_localization.cpp。

| 项目 | 参考仓库 | 当前包 |
|---|---|---|
| 定位 | FAST-LIO + open3d_loc 三维匹配 | 已适配的 FAST-LIO + 双尺度 ICP |
| 导航维度 | 2D costmap/平面运动 | 同样为平面导航 |
| 全局规划 | SmacPlanner2D | 保留 NavFn A*（nav_aplanner） |
| 局部规划 | MPPI DiffDrive | MPPI DiffDrive |
| 静态地图 | 地面/障碍分类累积 OccupancyGrid | 从现有 PCD 离线分类投影 |
| 地图坐标 | README 要求地面 z=0 | 保留已验证 PCD，用 floor_z 指定地面 |
| 通信 | Zenoh、容器化 | 保留 PC2 的 Fast DDS 环境 |
| 执行接口 | twist_mux + SDK LocoClient | 最终 gate 输出接现有 G1 SDK 桥 |

参考源码的分类顺序是先 FREE 后 OCCUPIED，未知格保持未知；本包采用同一原则，但按 PCD 全局地面高度分类，不照搬其 body-frame 阈值。
参考仓库 YAML 中的某些参数与 Humble 接口不完全相同，因此不整体复制参数。当前局部 costmap 保持 camera_init，避免 ICP 修正直接成为局部坐标跳变。
`ws_slam`（用户本次称 slam_ws）按此前远程检查保留其平面里程计/传感器→costmap→Nav2→速度桥的组织方式；本次 PC2 关机，未重新读取该目录。

- [参考 Nav2 参数](https://github.com/leokkzzhzzz/g1_3d_nav_ros2/blob/main/botbrain/src/g1_pkg/config/nav2_params.yaml)
- [参考栅格累积](https://github.com/leokkzzhzzz/g1_3d_nav_ros2/blob/main/tools/mapping/grid_accumulator.py)
- [参考运行流程](https://github.com/leokkzzhzzz/g1_3d_nav_ros2/blob/main/tools/nav/nav2_launch.sh)

本次新增转换/部署文件只完成静态检查，按要求未在本地运行导航，也未连接 PC2。此前的测试结果不代表本次转换工具已用真实地图验证。
