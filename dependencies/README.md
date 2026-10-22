# 第三方二进制依赖

本目录下的二进制依赖**不包含在 Git 仓库中**，因为它们体积大（wheel 约 129 MB，SDK 静态库约 80 MB），
且都是可从上游重新获取的第三方产物。`deploy_g1.sh` 会从这里读取它们完成编译。

## 需要哪些依赖

| 路径 | 内容 | 来源 |
|------|------|------|
| `unitree_sdk2/` | Unitree 官方 SDK2 源码与 ARM64 库 | https://github.com/unitreerobotics/unitree_sdk2 |
| `livox_sdk_arm64/` | Livox 雷达 SDK（ARM64） | https://github.com/Livox-SDK/Livox-SDK2 |
| `wheels/` | 离线 pip wheel（aarch64 / CPython 3.10） | PyPI，见 `requirements-g1.txt` |
| `requirements-g1.txt` | Python 依赖版本清单 | 本仓库 |

## 系统依赖

语音功能（ASR 回声消除、VAD）额外需要两个系统库，`deploy_g1.sh` 不装它们，
在目标机上单独执行：

```bash
bash src/g1_nav3d/tools/install_speech_dependencies.sh
```

对应 `libspeexdsp1` 与 `libwebrtc-audio-processing1`。
**缺少这两个库时语音模块会明确报错，文字对话仍可正常使用。**

## 获取方式

### 在线环境（推荐）

`unitree_sdk2` 与 `livox_sdk_arm64` 从上游 clone 或直接用 apt/官方渠道安装；
`wheels/` 可由 `deploy_g1.sh` 在联网时从 PyPI 下载，不需要预置。

### 离线环境

在**同为 ARM64 且 Python 3.10**的机器上预下载 wheel：

```bash
pip download -r dependencies/requirements-g1.txt \
  --only-binary=:all: --platform manylinux2014_aarch64 \
  --python-version 310 --implementation cp -d dependencies/wheels
```

注意：wheel 必须匹配目标机的 Python 版本与架构。在 x86 机器上直接 `pip download`
得到的 wheel 无法在 G1 PC2 上安装。

## 目录结构

把上述内容放到本目录后，目录应形如：

```
dependencies/
├── requirements-g1.txt
├── unitree_sdk2/          # 含 CMakeLists.txt、lib/aarch64、thirdparty/
├── livox_sdk_arm64/       # 含 lib/、include/
└── wheels/                # numpy / scipy / open3d 等 .whl
```

## 关于网络地址

仓库里的 IP 都是 **G1 内置网段**（`192.168.123.x`）和**宇树官方麦克风的组播组地址**
（`239.168.123.161`），各台机器人出厂一致，不是某台机器的私有配置。
一般无需修改；仅当你改过机器人或雷达的网段时才需要调整：

| 位置 | 配置项 | 默认值 |
|------|--------|--------|
| `src/livox_ros_driver2/config/MID360_config.json` | 主机 / 雷达 IP | `192.168.123.164` / `192.168.123.120` |
| `src/g1_nav3d/config/nav3d_g1.yaml` | `microphone_source` | `192.168.123.161` |
| `src/g1_nav3d/g1_nav3d/asr_node.py` | 组播组地址（代码内常量） | `239.168.123.161` |

⚠️ **组播组地址不要随意改**：它是官方麦克风的组播组，改错会导致 ASR
完全收不到音频（`IP_ADD_MEMBERSHIP` 加入的不是同一个组）。

相关环境变量说明见根目录 `.env.example`。
