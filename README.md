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

展厅固定播报的实机结果、参数和后续开发分支见 [2026-11-22 展厅版本记录](docs/field-release-2026-11-22.md)。

一套可直接部署到宇树 G1 PC2 的室内自主导航系统。机器人完成激光雷达建图后，
可在多层建筑（含楼梯、坡道）环境中自主规划路径、绕开障碍物，并在到达预设站点时
播放对应的展品讲解音频，用于展厅自动巡讲解航。

## Duplex 语音联调

### 本轮现场语音验收

**G1 全程原地静止，只负责机身收音和播音。** 虚拟底盘按 PC2 原站序走完 13 个播报站，F2 播完后模拟驶向 `S前等待点`，停稳后静默结束导览。现场部署、通过标准和回退步骤见[机身语音现场验收操作清单](docs/g1-body-audio-acceptance.md)。

### 后续真机导航联调

演示主机使用 Duplex Demo 的 `g1-integration` 分支。可使用浏览器收放音，也可按照下方步骤联调机身音频。PC2 的 `nav3d_duplex_bridge` 经 WSS 交换航点状态和控制请求。在 PC2 的 ROS 2 Python 环境安装 `websockets==16.0`，把 `DUPLEX_ROBOT_URL` 指向主机的 `/api/robot/navigation`，并给两侧配置同一个 `DUPLEX_ROBOT_TOKEN`。[Duplex 主机配置与两站验收](https://gitee.com/zszp/duplex-guide-demo/blob/g1-integration/README.md#L44)

在独立联调环境加载展厅的地图、定位 PCD、导航参数和任务 YAML。联调配置开启 `tour.enabled`，`mission.continuous` 沿用现场值。每个讲解站填写 `narration`。用下列参数启动候选链路，现场核对完毕后再按原操作流程使能运动。

```bash
ros2 launch g1_nav3d navigation_ui.launch.py \
  map:="$G1_NAV_MAP" pcd:="$G1_LOCALIZATION_PCD" \
  config_file:="$G1_EXPO_CONFIG" mission_file:="$G1_EXPO_MISSION" \
  tour_backend:=duplex auto_enable_motion:=false
```

- 连续航点由控制器判断到站和停留。逐站由航点管理器确认停稳，收到当站放行后再确认站稳，然后下发下一目标。逐站联调支持顺序放行和取消任务。
- `tour_backend:=legacy` 启动原语音节点。现场回退先停止并确认机身停稳，再使用归档的固定播报入口。
- `nav_duplex_pcm_audio --dry-run` 用于无界面软件台架。

展厅现场启用前，按 PC2 归档核对 `nav3d-fixed.launch.py` 的覆盖配置、任务下发和原 `START` 预检入口。上面的通用启动命令用于两站联调。

### 展厅 13 站与返程

将 PC2 归档中的 `waypoints-preview.yaml` 复制为 Duplex 任务，保留 S、A1 至 F2 的 13 个播报站和末尾的 `S前等待点`。各播报站沿用原文字讲稿，填在 `narration`。末点按原名称识别为导航终点。虚拟底盘的坐标由验收清单中的命令生成。

收到 F2 当前讲解的完整播放回执后，程序使用既有导航桥自动驶往 `S前等待点`。返程和到点时无自动播报，收到当前返程航点的停稳和完成回执后结束导览。本轮用虚拟底盘的停稳状态对照 `tour_return_departure` 和 `tour_ended`，并复核 F2 插话打断后保持停留、续讲播完才返程。

浏览器或机身收放音都使用新版主机补丁 `tools/duplex-host-body-audio.patch`。在干净的 Duplex `g1-integration` 基线 `5cdd6c4` 上应用，命令见验收清单第 2 步。

### 后续联调 G1 机身音频与实际行走

浏览器可以关闭。PC2 负责组播收音、回声消除、SDK 播放和导航，Duplex 主机运行会话服务和 Node.js 24 无界面客户端。先禁用运动验证机身收放音，再实走两站。

1. **准备 Duplex 主机。** 在 Duplex `g1-integration` 基线 `5cdd6c4` 的独立工作树应用本分支随附的补丁。`G1_EXPO_CHECKOUT` 指向本仓库的现场检出目录。沿用上节的 WSS 证书和两端共用的 `DUPLEX_ROBOT_TOKEN`。

   ```bash
   git apply --check "$G1_EXPO_CHECKOUT/tools/duplex-host-body-audio.patch"
   git apply "$G1_EXPO_CHECKOUT/tools/duplex-host-body-audio.patch"
   python server.py --host 127.0.0.1 --port 18765 --g1-body-audio \
     --lan-host "$DUPLEX_LAN_IP" --lan-https-port 18767 \
     --lan-cert "$DUPLEX_TLS_CERT" --lan-key "$DUPLEX_TLS_KEY"
   ```

2. **PC2 启动导航和机身音频。** 构建并加载 `g1_nav3d` 与 `g1_velocity_bridge`，确认已安装 `libspeexdsp1`、`libwebrtc-audio-processing1`。用上节命令保持 `auto_enable_motion:=false`，另一终端加载同一 ROS 2 工作区及 WSS 环境。SDK 网口沿用现场配置，收音默认用同一网口和 `192.168.123.161` 组播发送端。不同的收音网口或发送端分别用 `--microphone-interface`、`--microphone-source` 指定。

   ```bash
   ros2 run g1_nav3d nav3d_duplex_body_audio --interface "$G1_SDK_INTERFACE"
   ```

3. **静止验证并测量播放尾延迟。** 在 Duplex 主机访问 `/api/robot/status`，确认导航 `ready=true`，机身音频 `body_audio.ready=true`、`clock_source=sdk_estimate`。用同一主机上的另一终端运行下方命令，先从环境提供用于本次通话的 `DUPLEX_API_KEY`。对机身问几个长短不同的问题，听清楚回复，并在播报中插话验证停声。用时间同步的现场录音对照 PC2 的 `sdk_last_ack_ms`，记录最后一帧 SDK 回执到实际停声的最大时差，给该时差留出余量。只观察正常播完的回复来计算该时差。配置 `--echo-delay-ms` 后可复查纯播报时有无自触发和近端短口令是否清晰。

   ```bash
   curl -fsS http://127.0.0.1:18765/api/robot/status
   node tools/headless_tour.cjs 'http://127.0.0.1:18765/?arrival=server&resume=server'
   ```

4. **启用有等待时间的放行。** 结束无界面会话，停止 PC2 音频进程，使用实测并预留余量的毫秒数重启。程序在最后一帧 SDK 回执后等待该帧时长和配置的尾延迟，再报告 `tail_elapsed`。主机核对当前回复、样本数和收音连接，再用现有航点回执释放对应停站。Unitree SDK 的播放指令返回提交结果，实际播完时间需要现场确认。[Unitree AudioClient](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/robot/g1/audio/g1_audio_client.hpp#L68)

   ```bash
   ros2 run g1_nav3d nav3d_duplex_body_audio --interface "$G1_SDK_INTERFACE" \
     --playback-tail-ms "$G1_PLAYBACK_TAIL_MS"
   ```

5. **实走两站。** 确认 `clock_source=g1_sdk_guard`，现场按原流程使能运动，再重开无界面会话。核对机身报站是在停稳后，第一站插话时停播且没有提前离站，续讲和出发提示播完后才起步，第二站正常结束。现场记录 `tail_elapsed`、实际最后一个字和起步的顺序。麦克风断流时核对会话关闭和导航停车。

若遇到报站提前放行、无法听清或自触发，先从 PC2 取消任务并撤销运动使能，确认机身实际停稳，再停止无界面会话和 PC2 音频进程。可回到上节的浏览器收放音，或用归档的 `legacy` 入口恢复固定播报。

## 主要特性

- **激光雷达建图** — 基于 Livox MID360 + FAST-LIO，IMU 融合里程计；
  建图结束自动剔除地面上方 2.3 m 以上的房顶，保留墙体、柱子、低矮横梁与连通楼梯坡道
- **3D 地形导航** — 不只做平面导航：维护地面高度场，楼梯与坡道自动降速
  （平地 1 m/s、0.8 rad/s → 楼梯坡道 0.2 m/s、0.4 rad/s），
  并拒绝跨越"未观测支撑"的路径，避免把不可通行区域当成平地
- **定点讲解** — 多航点任务，到站对齐朝向后播报讲解；每站至少停留 5 秒且讲完才去下一站
- **大模型导览** — 接入 MiniMax：讲解文字实时合成语音（TTS），
  游客可语音提问打断讲解并对话；模型只能提出受校验的站点操作，
  无法直接设置速度、切换 FSM 或执行系统命令
- **语音交互** — MiniMax ASR 直接接收 G1 官方麦克风组播，唤醒词打断、
  SpeexDSP 回声消除 + WebRTC VAD 检测近端人声；文字对话无需唤醒
- **避障与安全保护** — 沿完整路径跟踪，遇障重规划；紧急防撞距离 0.4 m；
  高度异常、无路可走、定位失效、SDK 异常均触发停车
- **速度桥** — C++ 实现的速度下发桥，做限速、FSM 状态校验、超时保护，
  杜绝"命令已发但未被机体接受"的失控风险

## 界面预览

### RViz 定位

点 **2D Pose Estimate** 拖出当前位置和朝向，等待点云对齐。
若长时间看不到实时更新的绿色点云，大概率是位置点得不准或程序卡住，重启即可。

![RViz 定位](docs/images/rviz-localization.png)

### 航点方向与单点导航

红/蓝点云为三维占据栅格与地面支撑，蓝格为可通行支撑面，绿色为规划路径。
「航点方向」按住拖动可连续添加站点，松开即加入航点列表；
「2D Goal Pose」是单点导航，点完即走。

![航点方向与单点导航](docs/images/rviz-waypoints-and-goal.png)

### 航点任务与讲解面板

上表列出各航点坐标与到站朝向，选中某站即可在下方编辑该站名称与讲解文字。
讲解文字由 MiniMax 合成播报，留空则播放已导入的音频，两者都为空时保持 5 秒停留。
设置完成后点「保存」，下次打开无需重新设置。

![航点任务与讲解面板](docs/images/waypoint-panel-guide.png)

## 系统组成

```
nav_ws/
├── src/
│   ├── FAST_LIO/                  # 激光雷达惯性里程计（建图）
│   ├── FAST_LIO_LOCALIZATION/     # 基于静态地图的定位
│   ├── lidar_pkg/                 # 雷达数据桥接
│   ├── livox_ros_driver2/         # Livox MID360 驱动
│   ├── g1_nav/                    # 二维导航入口
│   ├── g1_nav3d/                  # ★ 3D 地形规划、航点任务、大模型导览、ASR、RViz 面板
│   ├── g1_nav3d_rviz/             # RViz 配置
│   └── g1_velocity_bridge/        # ★ C++ 速度下发桥与安全保护
├── missions/                      # 航点任务文件（示例：example_waypoints.yaml）
├── docs/images/                   # 使用说明配图
├── start_mapping.sh               # 建图入口
├── start_navigation3d.sh          # 导航入口（含导览与语音）
├── start_nav_velocity_bridge.sh   # 速度桥入口
├── stop_navigation.sh             # 停车
├── deploy_g1.sh                   # 一键安装与编译
├── 使用说明.md                     # 建图 / 导航 / 航点操作
├── 导览与大模型说明.md              # MiniMax 讲解、对话、ASR 细节
└── 部署说明.md                     # 部署步骤与版本差异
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

# 4. 语音功能需要两个系统库（可选，只用文字对话可跳过）
bash src/g1_nav3d/tools/install_speech_dependencies.sh

# 5. 配 MiniMax key（可选，不配也能导航和放已存音频）
export MINIMAX_API_KEY=你的key

# 6. 建图（开始时静止，等 IMU 初始化后再走；结束 Ctrl+C，等待保存 PCD）
bash start_mapping.sh

# 7. 导航（自动启动雷达、定位、规划与速度桥）
bash start_navigation3d.sh

# 8. 停车
bash stop_navigation.sh
```

导航启动后，在 RViz 中先做 **2D Pose Estimate** 确认定位健康，再开始任务。

详细操作见 [使用说明.md](使用说明.md)、[导览与大模型说明.md](导览与大模型说明.md) 与 [部署说明.md](部署说明.md)。

## 关于安全

本系统控制真实人形机器人运动，**请务必**：

- 先在 `dry_run` 模式验证速度桥与路径，再切到实机
- 急停遥控器随时在手
- 首次部署先在空旷场地低速验证
- 不要把 [deploy_g1.sh](deploy_g1.sh) 当作启动脚本——它只安装和编译，**不会让机器人动**

## 隐私说明

本仓库**不包含任何 API Key 或云服务凭据**。MiniMax 的 key 只从环境变量
`MINIMAX_API_KEY` 或 `~/.config/g1_tour/minimax.key`（权限须为 600）读取，
不写入源码、ROS 参数或航点文件；迁移源码不会带走 key。

真实场地的航点坐标（含讲解原文）、点云地图与编译产物均已移除，
相关文件已在 `.gitignore` 中排除，示例航点见
[missions/example_waypoints.yaml](missions/example_waypoints.yaml)。

## 配置大模型（可选）

不配 MiniMax 也能跑：导航、建图、已导入音频的到站播放都正常，
只是没有文字转语音和语音对话。

```bash
# 方式一：环境变量
export MINIMAX_API_KEY=你的key

# 方式二：key 文件（推荐）
mkdir -p ~/.config/g1_tour && chmod 700 ~/.config/g1_tour
echo 你的key > ~/.config/g1_tour/minimax.key
chmod 600 ~/.config/g1_tour/minimax.key
```

Key 申请见 https://platform.minimax.cn 。详见 [导览与大模型说明.md](导览与大模型说明.md)。

## 部署前提

本系统已在 G1 实机验证可用（建图、3D 导航、航点讲解、大模型对话与语音交互）。
部署到新机器时注意：

- 仓库不含二进制依赖与场地地图，需按 [dependencies/README.md](dependencies/README.md) 自行准备
- 语音功能需额外系统库：`bash src/g1_nav3d/tools/install_speech_dependencies.sh`
- 换场地后需重新建图并重新选择航点，旧地图坐标不能直接沿用
- 语音的回声消除效果与场地混响、游客距离相关，换场地后建议先现场试听确认

## 致谢

- [FAST_LIO](https://github.com/hku-mars/FAST_LIO) — 激光雷达惯性里程计
- [FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)
- [Livox ROS Driver2](https://github.com/Livox-SDK/livox_ros_driver2)
- [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2)
- [Nav2](https://github.com/ros-navigation/navigation2) — ROS 2 导航栈
- [jie_3d_nav](https://gitee.com/s-robot/jie_3d_nav)
- [MiniMax](https://platform.minimax.cn) — 大模型对话与语音合成/识别

## License

见 [LICENSE.md](LICENSE.md)。
