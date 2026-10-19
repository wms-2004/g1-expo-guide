# Unitree G1 室内导航避障与定点展品讲解系统

> **Unitree G1 Humanoid — Indoor SLAM Navigation, Obstacle Avoidance & Waypoint Exhibition Guide**
>
> 基于宇树 G1 人形机器人的室内建图、3D 地形导航、动态避障，以及到达定点后播放展品讲解音频的完整系统。
> ROS 2 Humble 工作空间，面向展厅 / 博物馆 / 展馆场景的自主巡讲解航。

[![ROS](https://img.shields.io/badge/ROS%202-Humble-blue)](https://docs.ros.org/en/humble/)
[![Platform](https://img.shields.io/badge/platform-Ubuntu%2022.04%20ARM64-orange)](https://ubuntu.com/)
[![Robot](https://img.shields.io/badge/robot-Unitree%20G1-111111)](https://www.unitree.com/g1)
[![License](https://img.shields.io/badge/license-see%20LICENSE-lightgrey)](LICENSE.md)

**关键词 / Keywords**: `unitree` `unitree-g1` `g1` `humanoid robot` `ROS 2` `SLAM` `navigation` `nav2` `obstacle avoidance` `path planning` `3D terrain navigation` `waypoint` `exhibition guide` `museum guide` `indoor navigation` `Livox MID360` `FAST-LIO` `激光雷达导航` `人形机器人导航` `室内导航` `导航避障` `定点讲解` `展品讲解` `导览机器人` `建图` `路径规划`

---

## 这是什么

一套可直接部署到宇树 G1 PC2 的室内自主导航系统。机器人完成激光雷达建图后，
可在多层建筑（含楼梯、坡道）环境中自主规划路径、绕开障碍物，并在到达预设站点时
播放对应的展品讲解音频，用于展厅自动巡讲解航。

## 主要特性

- **激光雷达建图** — 基于 Livox MID360 + FAST-LIO，IMU 融合里程计；
  建图结束自动剔除地面上方 2.3 m 以上的房顶，保留墙体、柱子、低矮横梁与连通楼梯坡道
- **3D 地形导航** — 不只做平面导航：维护地面高度场，楼梯与坡道自动降速
  （平地 1 m/s、0.8 rad/s → 楼梯坡道 0.2 m/s、0.4 rad/s），
  并拒绝跨越"未观测支撑"的路径，避免把不可通行区域当成平地
- **定点讲解** — 多航点任务，到站触发本地音频讲解；每站先原地对齐朝向再停留 5 秒
- **避障与安全保护** — 沿完整路径跟踪，遇障重规划；紧急防撞距离 0.4 m；
  高度异常、无路可走、定位失效、SDK 异常均触发停车
- **速度桥** — C++ 实现的速度下发桥，做限速、FSM 状态校验、超时保护，
  杜绝"命令已发但未被机体接受"的失控风险

## 界面预览

### RViz 导航界面

红/蓝点云为三维占据栅格与地面支撑，蓝格为可通行支撑面；
绿色为规划路径。使用「航点方向」工具按住拖动可连续添加站点，
松开即加入当前航点列表；「2D Goal Pose」则是单点导航，点完即走。

![RViz 导航界面](docs/images/rviz_navigation.png)

### 航点任务与讲解面板

上表列出各航点的坐标与到站朝向，选中某站即可在下方编辑该站的讲解文本。
留空表示沿用已有音频，两者都为空则保持 5 秒停留。
设置完成后点「保存」，下次打开无需重新设置。

![航点任务与讲解面板](docs/images/waypoint_panel.png)

## 系统组成

```
nav_ws/
├── src/
│   ├── FAST_LIO/                  # 激光雷达惯性里程计（建图）
│   ├── FAST_LIO_LOCALIZATION/     # 基于静态地图的定位
│   ├── lidar_pkg/                 # 雷达数据桥接
│   ├── livox_ros_driver2/         # Livox MID360 驱动
│   ├── g1_nav/                    # 二维导航入口
│   ├── g1_nav3d/                  # ★ 3D 地形规划、航点任务、讲解音频、RViz 面板
│   ├── g1_nav3d_rviz/             # RViz 配置
│   └── g1_velocity_bridge/        # ★ C++ 速度下发桥与安全保护
├── missions/                      # 航点任务文件（示例：example_waypoints.yaml）
├── start_mapping.sh               # 建图入口
├── start_navigation3d.sh          # 导航入口
├── start_nav_velocity_bridge.sh   # 速度桥入口
├── stop_navigation.sh             # 停车
└── deploy_g1.sh                   # 一键安装与编译
```

## 环境要求

| 项目 | 要求 |
|------|------|
| 机器人 | Unitree G1（PC2，ARM64） |
| 系统 | Ubuntu 22.04 |
| ROS | ROS 2 Humble |
| 雷达 | Livox MID360 |
| Python | 3.10 |

## 快速开始

```bash
# 1. 克隆到 G1 PC2 的 ~/nav_ws
git clone <this-repo> ~/nav_ws
cd ~/nav_ws

# 2. 按 dependencies/README.md 准备第三方二进制依赖

# 3. 安装并编译（只安装编译，不启动机器人）
bash deploy_g1.sh --check    # 先做环境自检
bash deploy_g1.sh

# 4. 建图（开始时静止，等 IMU 初始化后再走；结束 Ctrl+C，等待保存 PCD）
bash start_mapping.sh

# 5. 导航（自动启动雷达、定位、规划与速度桥）
bash start_navigation3d.sh

# 6. 停车
bash stop_navigation.sh
```

导航启动后，在 RViz 中先做 **2D Pose Estimate** 确认定位健康，再开始任务。

详细操作见 [使用说明.md](使用说明.md) 与 [部署说明.md](部署说明.md)。

## 关于安全

本系统控制真实人形机器人运动，**请务必**：

- 先在 `dry_run` 模式验证速度桥与路径，再切到实机
- 急停遥控器随时在手
- 首次部署先在空旷场地低速验证
- 不要把 [deploy_g1.sh](deploy_g1.sh) 当作启动脚本——它只安装和编译，**不会让机器人动**

## 隐私说明

本仓库**不包含**任何 API Key、Token 或云服务凭据，系统完全离线运行，
展品讲解使用本地音频文件。真实场地的航点坐标、点云地图与网络配置均已移除，
替换为示例数据；相关文件已在 `.gitignore` 中排除。

## 待办与已知问题

- 打包前定位曾出现 fitness 约 0.94、未过 0.95 门槛，**需现场重新定位确认恢复后使用**
- 提速后的实机转身测试尚未完成
- 仓库不含二进制依赖与场地地图，需按 `dependencies/README.md` 自行准备

## 致谢

- [FAST_LIO](https://github.com/hku-mars/FAST_LIO) — 激光雷达惯性里程计
- [FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)
- [Livox ROS Driver2](https://github.com/Livox-SDK/livox_ros_driver2)
- [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2)
- [Nav2](https://github.com/ros-navigation/navigation2) — ROS 2 导航栈
- [jie_3d_nav](https://gitee.com/s-robot/jie_3d_nav)

## License

见 [LICENSE.md](LICENSE.md)。
