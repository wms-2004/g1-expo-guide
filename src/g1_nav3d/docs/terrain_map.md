# PC2 局部地面地图

2026-10-07：将原始 ICP 地图和导航内部找平坐标的变换写入地图元数据，并保存局部地面高度。FAST-LIO、ICP、原始 PCD 与速度安全链沿用现有实现。

当前统一入口输出：`/home/unitree/nav_ws/maps/scans_static_terrain3d.yaml`（导航）与 `scans_static_terrain2d.yaml`（二维查看）。地图的 NPZ 保存 `ground_height`；没有可信地面观测的列为 NaN。局部地面图格式为 v3，旧读取器会明确拒绝；现有 v1/v2 地图仍可读取。NPZ 直接加载时也读取同名 YAML，避免丢失找平变换。局部地面约束不支持导出为 `.bt`，防止转换时静默丢失未知支撑约束。

局部方法在 0.9 米分区中拟合连续坡面和多个独立踏面高度峰，至少 8 个观测点，检查水平分布、坡度与残差；只接受有平面内点的栅格列，不混合各踏面高度。还对最长边不超过 0.35 米、坡度及高差一致的观测三角形内部补采样缝隙；只补小范围。封闭的小洞限制为：最远离已观测地面 0.15 米，周围高差不超过 0.10 米。原占据体素保留；支撑板铺在已识别地面以下，厚度 0.20 米。未知、大洞、边缘与上下台阶之间不补地板。

统一入口自动使用 PCD 的高度范围，保留连续楼梯/坡道的累计高度。新建图静止初始化时以 IMU 重力确定世界竖直轴，转换只平移高度参考，不能把真实坡面当作地图倾斜旋平。单个 XY 仍只保留最低可见支撑；上下重叠楼层需要独立地面层，尚未适配。没有原始扫描位姿，PCD 不能证明未命中区域是真实自由空间。

规划候选格限定在已识别地面之上，仍经过原有机体净空、边缘、预禁行判定。起终点在地图外或没有可信地面支撑时返回失败，不吸附到墙顶。地面高度吸附使用已识别地面，避免选择桌面等任意占据块顶面。

## 重新生成

必须输入原始 PCD，不能把已找平文件再次套用同一个变换。工具会检查变换记录的 source。

```bash
source /opt/ros/humble/setup.bash
python3 /home/unitree/nav_ws/src/g1_nav3d/tools/build_map.py \
  /home/unitree/nav_ws/src/FAST_LIO/PCD/scans.pcd \
  --input-transform /home/unitree/nav_ws/src/FAST_LIO/PCD/scans_level_T.yaml \
  --out /home/unitree/nav_ws/maps/scans_terrain3d \
  --res 0.1 --z-min -1.2 --z-max 3.0 \
  --local-ground --ground-cell 0.6 --ground-search -1.0 1.2 \
  --ground-max-gap 0.15 --floor-thickness 0.2 \
  --terrain-2d /home/unitree/nav_ws/maps/scans_terrain2d
```

二维图使用相对局部地面高度 0.20～1.80 米判障碍。原始点云的地面厚度、重影仍可能影响判障碍；本次没有删除这些原始观测。大块缺观测区域需要补扫或检查原始建图数据。二维 YAML 的坐标在 `map_level`，不可将其当作原始 `map` 直接叠加。

## 查看

```bash
bash /home/unitree/nav_ws/start_terrain_view.sh
```

查看器发布：红色 `/voxels/occupied` 占据、绿色 `/voxels/traversable` 可通行、蓝色 `/voxels/ground` 已识别地面、`/terrain/map` 二维局部高度投影。

独立查看器不启动定位。需要初始化定位和规划目标时使用下面的统一导航入口。

找平地图的显示坐标为 `map_level`；查看器和导航规划器发布一致的 `map -> map_level` 静态 TF，其矩阵是找平变换的逆。在 RViz 选择 Fixed Frame=`map_level` 可看找平图，选择 `map` 可与原始 PCD/定位叠加。导航规划器按消息 frame 转换目标和必经点，在内部转换至找平系，输出路径转换回原始 `map`。地图查看配置为 `rviz/terrain_view.rviz`。

## 导航预览

运行统一入口：

```bash
bash /home/unitree/nav_ws/start_navigation3d.sh rviz:=true
```

入口自动启动 FAST-LIO 与 ICP 定位；若已经存在 `/global_localization` 则复用现有定位，若 `/cloud` 没有发布者则启动雷达桥接。可以显式传入 `start_localization:=false` 或 `start_lidar_bridge:=false`。内部两个 launch 的参数分别作用于自己的作用域，PCD 的 `map` 参数不会覆盖导航栅格路径。

默认 RViz 为 `rviz/nav3d.rviz`，Fixed Frame=`map_level`，自由 Orbit 视角，刷新上限 15 FPS。规划仍使用完整 0.1 米地图；三维预览采用 0.2 米表面格点，去掉不可见的内部格子，使用不透明方形点替代大量实体方块，且只锁存发布一次。二维 `/terrain/map` 保持 0.1 米分辨率，未抽稀。地面预览按显示分辨率聚合已观测高度，不填未知支撑。

PC2 的 NoMachine 虚拟屏幕（`:100*`）自动使用现有 `/usr/NX/scripts/vgl/vglrun -d egl -c proxy`，将 RViz 接到 NVIDIA Orin GPU；实测普通入口为 Mesa llvmpipe 软件渲染，VirtualGL/EGL 为 NVIDIA Tegra Orin。没有安装驱动或更改远程桌面服务。可显式传入 `rviz_prefix:=''` 关闭此入口。

关闭“三维占据栅格”和“地面支撑(蓝)”即可单独查看二维图。需要更细的预览可以传入 `display_voxel_size:=0.1`；需要实体方块可以加 `display_style:=cubes`，会增加渲染负载。这两个选项均不改变规划和碰撞检查的地图。

在“2D Pose Estimate”工具中左键按住、拖出朝向、松开。消息发到 `/nav3d/initialpose`，导航适配器在已识别地面处补上传感器高度及倒置姿态，再变换到原始 `map`，发到原定位已有的 `/initialpose_3d` 接口。`initial_body_roll` 默认 π，适配此机器人倒置 IMU；`initial_sensor_height=0` 时从找平变换估算约 1.396 米，可以通过规划器同名 ROS 参数改成实测 IMU 离地高度。落在未知地面的点击会拒绝并提示，不猜测高度。

定位成功后使用“2D Goal Pose”同样按住、拖出朝向、松开，直接发布 `/goal_pose` 给自定义规划器，不依赖 Nav2 Action。界面显示 `/nav3d/plan` 路径和 `/cur_scan_in_map` ICP 匹配点云；未完成初始化前没有匹配点云是正常状态。估计姿态的紫色箭头是初始化种子，不代表已经匹配成功。

新入口默认输出 `/cmd_vel_preview`。导航仍使用原速度平滑与速度闸门；实际运动出口可显式指定 `cmd_vel_topic:=/cmd_vel`。本次验证包括 PC2 离线地图、隔离 ROS 消息链路及真实入口启动，不代表已验证 G1 的步态、台阶能力或实机行走。

备份位于 `/home/unitree/nav_ws/deploy/ground_fix_20261007_30uj6A/`。原查看地图位于 `/home/unitree/nav3d_review/out/scans_level_vox.yaml`。

RViz/统一入口修改前的备份：`/home/unitree/nav_ws/deploy/rviz_tools_20261007_EZFtbt/before.tar.gz`。

性能优化前的备份：`/home/unitree/nav_ws/deploy/rviz_performance_20261007_2Mj9nr/before.tar.gz`。启动脚本使用文件锁并检测已有规划器，重复执行会提示并退出，避免重复导航节点。

2026-10-10 更新：支撑面保留测量高度；脚面体素选其上方格心，避免 15 cm 踏面量化后与下一阶误碰撞。地图算法版本 4，统一入口检测旧缓存并从原始静态 PCD 自动重建。地面坡度上限仍为 0.35（约 19.3°），此值是软件提取门槛，不是原厂步态能力认证。

踏面边缘采样缝隙还可由同一行/列的两个原始观测支撑点补齐，跨度最多 0.35 米，检查高度差和坡度；不使用推断点延长补洞范围。
