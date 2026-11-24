# G1 机身语音现场验收操作清单

本轮用 **G1 机身麦克风和扬声器** 验证展厅导览。G1 全程站稳，运动使能保持关闭。Ubuntu 22.04 或 WSL2 上的虚拟底盘负责模拟出发、到站、停稳和返程。使用 PC2 原任务里的站名、顺序和讲解文字，模拟坐标只用于语音时序验收。

| 位置 | 本轮运行 |
| --- | --- |
| G1 的 PC2 | 机身收音、回声消除、SDK 扬声器播放 |
| Duplex 主机 | Duplex 服务和无界面导览客户端 |
| ROS 2 台架 | 虚拟底盘、航点管理器和导航桥，可与 Duplex 主机同机 |

## 1. 核对 PC2 环境和停机状态

**操作**　确认 PC2 的 Ubuntu 22.04、ARM64 和 ROS 2 Humble 环境，记下原部署使用的 Unitree SDK2 根目录、SDK 网口和麦克风网口。原展厅运行中时，按现场流程取消任务并确认机身停稳。使用固定版入口时，由现场操作员执行 `~/g1-expo stop`。本轮 PC2 只启动音频节点，台架负责模拟导航与速度反馈。

```bash
uname -m
cat /etc/os-release
ip -br addr
~/g1-expo status
```

**通过**　机身实际静止，旧导览已停止，现场操作员知道如何用原有方式停车。已找到 PC2 归档路线和原启动入口。

**回退**　旧任务状态不明确时先按原流程停车，再复核进程和现场状态。沿用已验证的 PC2 环境及容器，确认组播网口可访问后再联调。

## 2. 拉取分支并应用配套主机补丁

**操作**　在 PC2 和软件台架各自准备独立目录，拉取同一个 `feature/station-voice`。下面的命令均为 Bash。每个新终端先设定自己机器上的路径，克隆只做一次。

```bash
CHECK="$HOME/g1-duplex-voice-check"
EXPO="$CHECK/expo"
DUPLEX="$CHECK/duplex"
mkdir -p "$CHECK/logs"
git clone --single-branch -b feature/station-voice \
  https://github.com/wms-2004/g1-expo-guide.git "$EXPO"
git -C "$EXPO" merge-base --is-ancestor 173c911 HEAD && git -C "$EXPO" rev-parse --short HEAD
```

在 Duplex 主机检出同一版本的 Expo 源码以取补丁，再准备独立的 Duplex 工作树。若主机和台架同机，直接使用上一步的 `EXPO`。

```bash
git clone --single-branch -b g1-integration \
  https://gitee.com/zszp/duplex-guide-demo.git "$DUPLEX"
git -C "$DUPLEX" switch --detach 5cdd6c474fb9bc6304bc613a708d459a721dc48c
git -C "$DUPLEX" apply --check "$EXPO/tools/duplex-host-body-audio.patch" &&
  git -C "$DUPLEX" apply "$EXPO/tools/duplex-host-body-audio.patch"
git -C "$DUPLEX" diff --check
```

**通过**　PC2 和台架的 Expo 提交一致，包含 `173c911`。主机补丁从 `5cdd6c4` 干净检出应用成功。记录现场实际提交号。

**回退**　缺少提交时先核对远端分支和访问权限。补丁检查失败时换一个新的 `5cdd6c4` 检出，使用同一次 Expo 检出的补丁。原工作区继续作为回退入口。

## 3. 复制原路线和讲稿并生成虚拟任务

**操作**　在 PC2 复制现场归档的 `waypoints-preview.yaml`，将副本传到 ROS 2 台架的 `$CHECK/expo-original.yaml`。按顺序核对 S、A1、A2、B1、B2、C1、C2、D1、D2、E1、E2、F1、F2，末尾是 `S前等待点`。若某播报站原来只挂了 WAV，把对应的原文字讲稿填进副本的 `narration`。

```bash
ARCHIVE="$HOME/g1-humble-20261117-d4911f/nav_ws/diagnostics/guide-expo-20261122-broadcast050-fixed-s"
cp "$ARCHIVE/waypoints-preview.yaml" "$CHECK/expo-original.yaml"
```

在台架建立 Python 环境并生成模拟任务。脚本检查站序和文字讲稿，使用已在软件台架验过的虚拟坐标。保留整份 PC2 原路线用于现场归档。

```bash
python3 -m venv --system-site-packages "$CHECK/lab-venv"
"$CHECK/lab-venv/bin/python" -m pip install websockets==16.0 pytest PyYAML
"$CHECK/lab-venv/bin/python" - "$CHECK/expo-original.yaml" "$CHECK/expo-virtual.yaml" <<'PY'
from pathlib import Path
import sys
import yaml

source, target = map(Path, sys.argv[1:])
task = yaml.safe_load(source.read_text(encoding="utf-8"))
rows = task.get("waypoints") if isinstance(task, dict) else None
expected = ["S"] + [f"{letter}{number}" for letter in "ABCDEF" for number in (1, 2)] + ["S前等待点"]
if not isinstance(rows, list) or not all(isinstance(row, dict) for row in rows):
    raise SystemExit("任务 YAML 缺少有效的 waypoints 列表")

names = [str(row.get("name") or "").split(maxsplit=1) for row in rows]
if [part[0] if part else "" for part in names] != expected:
    raise SystemExit("站序应为 S、A1、A2 至 F1、F2，最后一项为 S前等待点")
missing = [code for code, row in zip(expected[:-1], rows[:-1])
           if not isinstance(row.get("narration"), str) or not row["narration"].strip()]
if missing:
    raise SystemExit("请先补齐文字 narration：" + "、".join(missing))

virtual = [
    dict(name=row["name"], narration=row["narration"],
         position=[round(2.05 + 0.65 * index, 2), 3.05, 0.0], orientation=None)
    for index, row in enumerate(rows[:-1])
]
virtual.append(dict(name=rows[-1]["name"], position=[2.05, 3.85, 0.0], orientation=None))
target.write_text(yaml.safe_dump(dict(frame_id="map", waypoints=virtual),
                                 allow_unicode=True, sort_keys=False), encoding="utf-8")
print("13 个播报站 + 返程等待点，已生成虚拟任务")
print(" → ".join(expected))
PY
```

**通过**　脚本打印 13 个播报站及一个返程等待点，`F2` 后只有 `S前等待点`。虚拟任务含原站名和原讲稿。

**回退**　脚本报缺讲稿或站序错误时，从原归档重新复制，按站号核对后修正副本。旧固定播报的 WAV 和路线留在原工作区，供原流程使用。

## 4. 分别构建台架和 PC2 部署包

**操作**　在 Ubuntu 22.04 或 WSL2 台架加载 Humble，确保 `rclpy`、`numpy`、`scipy` 和 `cv2` 可由台架 Python 导入，使用 `colcon` 构建 `g1_nav3d`。台架使用 ROS 2 虚拟里程计。

```bash
source /opt/ros/humble/setup.bash
mkdir -p "$CHECK/ros-lab"
cd "$CHECK/ros-lab"
colcon build --base-paths "$EXPO/src/g1_nav3d" --packages-select g1_nav3d
source "$CHECK/ros-lab/install/local_setup.bash"
"$CHECK/lab-venv/bin/python" -c 'import rclpy, numpy, scipy, cv2, yaml, pytest, websockets'
ros2 pkg prefix g1_nav3d
```

在 PC2 加载原展厅的 ROS 环境，使用同一 SDK2 根目录构建新的音频部署包。将下面两个变量设为现场绝对路径。若旧部署在容器内，在能看到原 SDK2 和音频网口的环境操作。

```bash
read -r -p '原 ROS 工作区绝对路径 ' LEGACY_WS
read -r -p '原 Unitree SDK2 根目录绝对路径 ' SDK2_ROOT
source "$LEGACY_WS/localization_env.sh"
mkdir -p "$CHECK/ros-pc2"
cd "$CHECK/ros-pc2"
colcon build --base-paths "$EXPO/src/g1_nav3d" "$EXPO/src/g1_velocity_bridge" \
  --executor sequential --cmake-args "-DUNITREE_SDK2_ROOT=$SDK2_ROOT"
source "$CHECK/ros-pc2/install/local_setup.bash"
python3 -m venv --system-site-packages "$CHECK/pc2-venv"
"$CHECK/pc2-venv/bin/python" -m pip install websockets==16.0
"$CHECK/pc2-venv/bin/python" -c 'import numpy; from websockets.sync.client import connect'
ros2 pkg prefix g1_velocity_bridge
ros2 pkg executables g1_nav3d
test -x "$(ros2 pkg prefix g1_velocity_bridge)/lib/g1_velocity_bridge/nav_duplex_pcm_audio"
ros2 run --prefix "$CHECK/pc2-venv/bin/python" g1_nav3d nav3d_duplex_body_audio --help
```

**通过**　两侧的包前缀都指向各自联调目录。PC2 能找到 `nav3d_duplex_body_audio` 和 `nav_duplex_pcm_audio`。PC2 已有 `libspeexdsp1` 和 `libwebrtc-audio-processing1`，可用项目的语音依赖脚本检查并补齐。

**回退**　Python 导入失败时检查对应终端的 ROS overlay 和虚拟环境。C++ 找不到 SDK 库时核对 PC2 的 ARM64 SDK 路径和 `nlohmann-json3-dev`。语音库缺失时，从 Expo 检出执行 `bash src/g1_nav3d/tools/install_speech_dependencies.sh`。修复在联调目录内重做，原部署从原终端进入。

## 5. 启动 Duplex 服务和虚拟导航

**操作**　准备局域网 WSS 地址和证书。填写 Duplex 主机绑定的 IPv4、证书及私钥，两个客户端使用证书覆盖的主机名或 IP，并信任其 CA。给 Duplex 服务、ROS 2 台架和 PC2 音频进程分别在各自启动终端载入同一个 `DUPLEX_ROBOT_TOKEN`。可在 Bash 中用下面的方法输入，令牌和 API Key 由现场负责人单独提供。

```bash
read -rs -p '共享机器人令牌 ' DUPLEX_ROBOT_TOKEN
printf '\n'
export DUPLEX_ROBOT_TOKEN
```

在 Duplex 主机启动服务。若主机用 Windows，可沿用原 `g1-integration` 的 PowerShell 启动命令，加入 `--g1-body-audio`，用同一台 Windows 主机运行后面的 Node 客户端。

```bash
read -r -p 'Duplex 主机局域网 IPv4 ' DUPLEX_LAN_IP
read -r -p 'TLS 证书绝对路径 ' DUPLEX_TLS_CERT
read -r -p 'TLS 私钥绝对路径 ' DUPLEX_TLS_KEY
cd "$DUPLEX"
python3 -m venv "$CHECK/duplex-venv"
"$CHECK/duplex-venv/bin/python" -m pip install -r requirements.txt
"$CHECK/duplex-venv/bin/python" -u server.py \
  --host 127.0.0.1 --port 18765 --g1-body-audio \
  --lan-host "$DUPLEX_LAN_IP" --lan-https-port 18767 \
  --lan-cert "$DUPLEX_TLS_CERT" --lan-key "$DUPLEX_TLS_KEY"
```

在 ROS 2 台架的新终端使用步骤 4 的 overlay，选一个空闲的非零 ROS 域。将 `DUPLEX` 设为台架可读的、已应用同一补丁的 Duplex 源码目录。分开部署时，可按步骤 2 在台架准备一份副本。`--bridge-to` 将虚拟导航连到主机，机身音频由 PC2 另行连接。

```bash
source /opt/ros/humble/setup.bash
source "$CHECK/ros-lab/install/local_setup.bash"
export ROS_DOMAIN_ID=185 ROS_LOCALHOST_ONLY=1
read -r -p '证书覆盖的主机名或 IP ' DUPLEX_WSS_HOST
read -r -p '信任的 CA 文件绝对路径 ' SSL_CERT_FILE
export SSL_CERT_FILE
export DUPLEX_ROBOT_URL="wss://$DUPLEX_WSS_HOST:18767/api/robot/navigation"
"$CHECK/lab-venv/bin/python" "$DUPLEX/tools/g1_ros_lab.py" \
  --unitree "$EXPO" --route "$CHECK/expo-virtual.yaml" --dwell 0.4 \
  --bridge-to "$DUPLEX_ROBOT_URL"
```

**通过**　在 Duplex 主机新终端运行 `curl -fsS http://127.0.0.1:18765/api/robot/status`，看到 `connected=true`、`ready=true`、`active=false`、`owned=false`。`body_audio.ready` 此时为 `false`。台架终端有虚拟路线启动日志，PC2 继续保持静止。

**回退**　`connected=false` 时先查 LAN 端口、证书名称和 CA、三个终端的共享令牌。`connected=true` 而 `ready=false` 时查台架的 ROS 环境和 YAML。地址绑定失败时以实际可达的主机局域网地址重启服务。若 WSL2 的地址无法被 PC2 访问，把 Duplex 服务启动在局域网可达的 Windows 主机，台架仍在 WSL2。

## 6. 用机身收放音标定尾延迟

**操作**　在 PC2 新终端加载原 ROS 环境和 `ros-pc2/install/local_setup.bash`，用同样的 WSS 地址、可信 CA 和共享令牌，只启动音频。SDK 与麦克风同一网口时使用下方命令。现场不同网口或音源可用 `--microphone-interface`、`--microphone-source` 指定。

```bash
read -r -p '原 ROS 工作区绝对路径 ' LEGACY_WS
source "$LEGACY_WS/localization_env.sh"
source "$CHECK/ros-pc2/install/local_setup.bash"
read -r -p 'Unitree SDK 网口 ' G1_SDK_INTERFACE
read -r -p '证书覆盖的主机名或 IP ' DUPLEX_WSS_HOST
read -r -p '信任的 CA 文件绝对路径 ' SSL_CERT_FILE
export SSL_CERT_FILE
export DUPLEX_ROBOT_URL="wss://$DUPLEX_WSS_HOST:18767/api/robot/navigation"
ros2 run --prefix "$CHECK/pc2-venv/bin/python" g1_nav3d nav3d_duplex_body_audio \
  --interface "$G1_SDK_INTERFACE" 2>&1 | tee "$CHECK/logs/pc2-estimate.log"
```

主机状态应出现 `body_audio.ready=true` 和 `clock_source=sdk_estimate`。在主机的另一个终端用 Node 24 启动无界面会话，先对机身问普通问题并听回答，暂时保持在等待开始阶段。

```bash
cd "$DUPLEX"
node --version
read -rs -p '本次 Duplex API Key ' DUPLEX_API_KEY
printf '\n'
export DUPLEX_API_KEY
node tools/headless_tour.cjs 'http://127.0.0.1:18765/?arrival=server&resume=server' \
  2>&1 | tee "$CHECK/logs/headless-estimate.log"
```

给录音设备和 PC2 对时，用录音起始的 Unix 毫秒时间加上最后一个字在录音里的偏移，与 PC2 的 `sdk_last_ack_ms` 比较。测多条自然播完的长短回复，取「末字时间减去最后一帧回执时间」的最大值，加上对时误差和播放抖动余量。将这个正整数毫秒值用作 `G1_PLAYBACK_TAIL_MS`。另选一段在播放时插话，确认能停声并听见回答，打断记录单独保留。

**通过**　回复确实从机身扬声器发出，机身能听见提问和插话。在无人说话时播放不会反复触发自己的问答。估算阶段无虚拟出发，PC2 有对应的 `estimated_end` 与 `interrupted`。若要验收字级续讲，可在主机检查 `/api/alignment/status` 的 `state=ready`，必要时设置现场已有的 `DUPLEX_ALIGN_MODEL` 再重启主机。

**回退**　`body_audio.ready=false` 时检查 PC2 进程、SDK 和麦克风网口及实测组播。已连接却无声时检查机身音量和 PC2 终端报错。回声明显时留在静止音频阶段，验证 `--echo-delay-ms` 和说话位置后再进入完整流程。没有可信尾延迟时保持 `sdk_estimate`，可用浏览器配合虚拟导航定位问题。

## 7. 用机身收放音模拟走完 13 站和返程

**操作**　先关闭无界面会话，再停止 PC2 音频进程。在同一 PC2 终端按标定值重启音频，继续保持 G1 静止。如果步骤 6 单独指定了麦克风网口、发送端或回声延迟，重启时也带上这些参数。

```bash
read -r -p '标定后的播放尾延迟（毫秒） ' G1_PLAYBACK_TAIL_MS
ros2 run --prefix "$CHECK/pc2-venv/bin/python" g1_nav3d nav3d_duplex_body_audio \
  --interface "$G1_SDK_INTERFACE" --playback-tail-ms "$G1_PLAYBACK_TAIL_MS" \
  2>&1 | tee "$CHECK/logs/pc2-full.log"
```

确认主机状态中 `body_audio.ready=true`、`clock_source=g1_sdk_guard`、`active=false`。在步骤 6 的主机客户端终端重开无界面会话。该入口默认到站自动开讲、答完自动续讲和站间自动前往。

```bash
cd "$DUPLEX"
node tools/headless_tour.cjs 'http://127.0.0.1:18765/?arrival=server&resume=server' \
  2>&1 | tee "$CHECK/logs/headless-full.log"
```

| 验收动作 | 通过标准 |
| --- | --- |
| 听完欢迎词，对机身说「开始导览吧」 | 首站出发提示实际播完，终端才显示虚拟底盘前往 S |
| 按顺序听 S 到 F2 的讲解 | 每站先出现台架到站，再从机身听到一次报站。报站播完后开讲一次，讲稿与本站相符 |
| 在 A1 至 F1 任意一站核对站间放行 | 讲解和该站出发提示播完，随后才进入下一站的 `travelling` |
| 在 F2 讲解中插话提问，答完确认续讲 | 出现 `interrupted` 时虚拟底盘留在 F2。需要时对机身说「继续讲」。续讲实际播完并出现对应的 `tail_elapsed` 后，才出现返程 |
| 等虚拟底盘驶向 `S前等待点` | 日志先显示返程 `travelling`，然后到点并进入 `ended`，整段没有自动报站、开讲或收尾播报 |
| 导览结束后查看主机状态 | `active=false`、`owned=false`，G1 全程原地站稳 |

**通过**　记录 13 个播报站与 1 个返程航点的顺序。主机启动终端打印的 `diagnostics/breakpoint/` 日志中核对 `transport_tour_return_departure` 和 `transport_tour_ended`，末条的 `ending_scope=return`。本轮登记为「机身语音与虚拟导航验收」。

**回退**　播报漏字、提前放行、重复开讲或返程终点出声时，先结束无界面会话并停止虚拟导航，保留 PC2 音频与主机日志。核对回复 ID、尾延迟与站点状态后新开会话复测。F2 讲解完成时若刚好出现新一轮交互，检查 `transport_tour_return_held`，让测试人员在末段保持安静再复验自动返程。

## 8. 关闭联调与交接记录

**操作**　依次用 Ctrl+C 结束无界面客户端、PC2 音频进程和台架，再停止本轮 Duplex 主机服务。停止主机前确认导航 `active=false`，异常时直接关闭台架并核对 G1 仍静止。记录实际提交号、使用的路线副本、尾延迟、F2 中断及返程日志的时点。

**通过**　本轮进程退出，机身静止。交接记录中包含 13 站验收结果和返程结束结果。

**回退**　若继续做软件问题定位，先关闭无界面会话释放导航控制权，在 Duplex 主机用 `http://127.0.0.1:18765/?tour=1&nav=ros2&arrival=server&resume=server` 配合同一虚拟路线测试浏览器收放音。需要回到原展厅时，从原工作区和原任务恢复固定播报入口，并按现场流程处理。

## 2026-11-24 实测记录

本轮在 PC2 的 Ubuntu 22.04 和 ROS 2 Humble 环境中联调，导航使用隔离 ROS 域内的虚拟底盘，G1 保持静止。机身使用实测的 200 毫秒播放尾延迟。

| 项目 | 已验证的结果 | 待处理 |
| --- | --- | --- |
| 机身播报停顿 | 同一段 11.773 秒录音，开播至播完回执从 19.735 秒降到 12.266 秒。现场听到第二段更流畅。 | 仍偶有短停顿。用同一录音对比少量提前送入 SDK 的效果，并核对送帧间隔和插话停播延迟。 |
| 麦克风上行 | 每轮 WebSocket 交换可上传最多 8 帧，每帧仍为 20 毫秒 PCM。旧端可沿用单帧交换。模拟 35 至 65 毫秒往返延迟时，接收速率从约 19.4 帧/秒升到 49.2 帧/秒。实机从之前约 18.1 帧/秒升到 47.8 帧/秒。 | 短讲稿复测在欢迎语播完后结束。说完一句话到听见回答的现场延迟待复测。 |
| 长讲解的待播缓冲 | A1 长讲解上报播放失败时已接收 492192 样本，已播 109120 样本，约剩 23.9 秒待播。扬声器连接仍就绪。 | 日志与 24 秒待播缓冲上限相符。补记溢出原因并验证主机按机身可用缓冲下发 PCM。 |
| 打断后的断点 | A1 纯中文实测收到插话，答完自动续讲，服务端记录 `fallback=false`，余下讲解播完后结束会话。 | S 站的 `Eric` 中连续三个词表外字符 `ric` 会卡住对齐，续讲退回从头播。修复后再用机身音频跑完整 13 站与静默返程。 |

[Expo 分支及部署说明](https://github.com/wms-2004/g1-expo-guide/blob/feature/station-voice/README.md) · [Duplex 主机基线及启动说明](https://gitee.com/zszp/duplex-guide-demo/blob/g1-integration/README.md)
