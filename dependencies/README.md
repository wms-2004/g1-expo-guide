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

## 关于雷达网络配置

`src/livox_ros_driver2/config/MID360_config.json` 中的 IP 已改为 Livox 官方文档示例值
（主机 `192.168.1.5`、雷达 `192.168.1.100`）。**换机器部署时必须改成你自己的网段**，
否则雷达数据收不到。相关环境变量说明见根目录 `.env.example`。
