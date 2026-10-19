# License

## 本仓库自有代码

`src/g1_nav/`、`src/g1_nav3d/`、`src/g1_nav3d_rviz/`、`src/g1_velocity_bridge/`
的 `package.xml` 中声明为 **Apache-2.0**。

> **注意：开源协议待你确认后填写。**
>
> 在你确定并填入具体协议之前，本仓库暂未放置 LICENSE 正文文件，
> 以避免做出未经你同意的授权声明。
>
> 常见选择：
> - **Apache-2.0** — 与各包 `package.xml` 现有声明一致，宽松且包含专利授权
> - **MIT** — 最宽松，条款最短
> - **BSD-3-Clause** — 与 FAST_LIO 一致
>
> 选定后，把对应正文放在本文件即可。

## 第三方组件

本仓库包含或依赖以下第三方组件，**各自保留其原始协议**，
请在使用前确认合规性：

| 组件 | 协议 | 来源 |
|------|------|------|
| `src/FAST_LIO/` | BSD | [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO) |
| `src/FAST_LIO_LOCALIZATION/` | **GPL-2.0** | [HViktorTsoi/FAST_LIO_LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION) |
| `src/livox_ros_driver2/` | MIT | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) |
| `src/lidar_pkg/` | 未声明 | 本仓库 |
| `dependencies/unitree_sdk2/` | 见上游 LICENSE | [unitreerobotics/unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2) |
| `dependencies/livox_sdk_arm64/` | 见上游 LICENSE.txt | [Livox-SDK/Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) |

### ⚠️ GPL-2.0 传染性提示

`src/FAST_LIO_LOCALIZATION/` 采用 **GPL-2.0**。GPL-2.0 具有传染性：
如果本仓库的自有代码与其存在链接、修改或衍生关系，整体分发可能需要
同样以 GPL-2.0 发布。

若你希望自有代码保持 Apache-2.0，需要确保自有包**不构成**对
`FAST_LIO_LOCALIZATION` 的衍生作品（典型做法：以独立进程、通过 ROS 2
话题与服务接口通信，而非链接其代码或直接修改其源码）。

**建议在发布前确认这一点。** 如有疑问，可咨询开源合规相关人员。

## 第三方数据集与地图

本仓库**不包含**任何真实场地地图、点云数据或航点坐标，
仅保留示例配置与代码。真实数据请自行采集，注意不要包含他人场地信息。
