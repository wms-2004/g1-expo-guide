# 静态地图增删（2026-10-09）

新增独立地图层，默认用于 MID360 建图。FAST-LIO 的局部 ikd-Tree、EKF、`/Odometry`、`/cloud_registered` 保持原有处理；定位入口 `pcd_save_en=false` 时不会启用本层。实时障碍点云仍保留动态物体，供导航避障使用。

## 启动 / 查看 / 保存

雷达按工作区《使用说明.md》启动，然后：

```bash
source /home/unitree/nav_ws/localization_env.sh
ros2 launch fast_lio mapping_mid360.launch.py rviz:=true static_map:=true
ros2 topic echo /static_map/status --once  # 另一个终端
```

RViz Fixed Frame=`camera_init`，Static map 为 `/static_map`（Reliable / Transient Local）。默认不显示含动态物体的 Registered scan；需要看当前扫描时可勾选。预览仅显示传感器周围 30 m，最多 15 万点、1 Hz；保存包含全部已确认体素。

`Ctrl+C` 后等待输出 `Static PCD saved`：`src/FAST_LIO/PCD/scans_static.pcd`。每个体素保留实际观测点及 intensity，字段兼容现有 ICP/PCD 转栅格工具。退出前处理剩余队列，临时文件写成功后再替换目标文件；空地图或处理失败不覆盖已有文件。旧 `scans.pcd` 不修改。

恢复原逐帧累积模式：

```bash
ros2 launch fast_lio mapping_mid360.launch.py rviz:=true static_map:=false
```

该模式仍保存 `scans.pcd`，RViz 需勾选 Registered scan。

## 增删规则 / 参数

`config/mid360.yaml` 中 `static_map`：

- 体素边长 `resolution=0.15 m`；每帧每格只投一次命中票。
- 新点至少被 `confirm_scans=5` 帧命中，跨度至少 `confirm_seconds=0.4 s`；相邻命中间隔超过 `max_hit_gap=2 s` 则候选重新确认。静态建图使用 `point_filter_num=1`，保留预处理后的全部有效点；定位仍使用原 YAML 的 3 点抽样。
- 从当前激光原点到真实测量端点做 3D 射线遍历。旧占据格被 `remove_misses=5` 帧射线完整穿过后删除；命中会重置空闲票。
- 测量端点前保留 `endpoint_margin=0.30 m`；同帧命中及其邻格优先于空闲证据，减少地面、墙面因测距抖动被误删。
- 不清理盲区、测量表面后方或超出 `max_range=30 m` 的格子。无返回、被遮挡、离开视野均不能证明原点为空，因此不删已确认点。
- 未确认候选超过 `candidate_ttl=6 s` 未命中才回收；这不是静态点的超时删除。
- 每帧最多 `max_rays=6000` 条射线；最多 `max_cells=2000000` 格。独立线程处理，队列最多两帧，过载丢旧待处理帧，统计显式可见。

`/static_map/status`：`confirmed`、`candidates`、`added_total`、`removed_total`、`rays`、`update_ms`、`capacity_drops`、`queue_drops`、`preview_points`。容量/丢帧非零时需检查地图规模、CPU 或参数；不要把丢帧期间的结果当作完成充分观察。

## 能力边界

这是时序/可见性过滤，不能语义识别“人”。站立超过确认时间的人、慢移物体仍可能暂时进入地图；移走后必须重新观察其原位置才能删除。未获得足够重观测的残影会保留。已有合成 PCD 缺少逐帧扫描及传感器原点，不能凭单个文件可靠恢复这种增删证据。

该层不排除动态点参与 FAST-LIO 前端匹配；密集人群导致的里程计误差需另外做前端动态点过滤。新的采样及重观测窗口已用真实点云离线对照，但仍需现场重新建图验证；保存的旧 PCD 不能恢复已被过滤的点。转换由导航脚本自动完成，保持重力竖直轴及真实坡道，不套用旧图的找平变换；完整命令见根目录说明书。

射线可见性、单帧去重及 occupied 优先规则参考 [OctoMap 官方接口说明](https://octomap.github.io/octomap/doc/classoctomap_1_1OccupancyOcTreeBase.html)。这里使用独立稀疏体素实现，没有增加 OctoMap/GPU/神经网络依赖，也不声称新增算法创新。

## 验证

```bash
source /opt/ros/humble/setup.bash
cd /home/unitree/nav_ws
colcon build --packages-select fast_lio --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
colcon test --packages-select fast_lio --event-handlers console_direct+
```

`test_static_map` 包含新增确认、帧内去重、移动轨迹、候选重置、移走删除/重新插入、遮挡/未观测保留、端点保护、单帧一次空闲票、负坐标/斜射线/平移原点、范围/无效输入、容量/显示上限、后台队列及异常处理。

`test/test_static_mapping_ros.py` 在独立 ROS Domain、localhost 中注入合成 IMU 与房间/前景点云，验证 ROS 发布、移走清除、里程计连续性及真实 PCD 导出；不连接机器人 SDK。必须另选测试输出目录，不能指向现有地图。真实有人移动的建图效果仍需现场验证。
