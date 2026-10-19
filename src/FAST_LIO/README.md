> 本工作区已移植到 ROS 2 Humble。构建、MID360 启动和数据格式要求见 [ROS2_MIGRATION.md](../../ROS2_MIGRATION.md)。下方为保留的上游 ROS 1 说明，旧 roslaunch/catkin 命令不适用于此工作区。

## 相关工作与扩展应用

**SLAM：**

1. [ikd-Tree](https://github.com/hku-mars/ikd-Tree)：用于三维 kNN 搜索的先进动态 KD-Tree。
2. [R2LIVE](https://github.com/hku-mars/r2live)：使用 FAST-LIO 作为激光雷达-惯性前端的高精度激光雷达-惯性-视觉融合系统。
3. [LI_Init](https://github.com/hku-mars/LiDAR_IMU_Init)：稳健、实时的激光雷达-IMU 外参初始化与时间同步工具包。
4. [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)：集成了**重定位**功能模块的 FAST-LIO。
5. [FAST-LIVO](https://github.com/hku-mars/FAST-LIVO) | [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)：先进的激光雷达-惯性-视觉里程计（LIVO）系统，具有高计算效率、鲁棒性和像素级精度。

**控制与规划：**

1. [IKFOM](https://github.com/hku-mars/IKFoM)：快速、高精度的流形卡尔曼滤波工具箱。
2. [UAV Avoiding Dynamic Obstacles](https://github.com/hku-mars/dyn_small_obs_avoidance)：FAST-LIO 在机器人规划中的一种实现。
3. [UGV Demo](https://www.youtube.com/watch?v=wikgrQbE6Cs)：在可微流形上的模型预测轨迹跟踪控制。
4. [Bubble Planner](https://arxiv.org/abs/2202.12177)：利用滚动走廊规划高速、平滑的四旋翼轨迹。

<!-- 10. [**FAST-LIVO**](https://github.com/hku-mars/FAST-LIVO)：快速、紧耦合的稀疏直接激光雷达-惯性-视觉里程计。 -->

## FAST-LIO
**FAST-LIO**（Fast LiDAR-Inertial Odometry，快速激光雷达-惯性里程计）是一个计算效率高且鲁棒的激光雷达-惯性里程计软件包。它使用紧耦合的迭代扩展卡尔曼滤波器融合激光雷达特征点与 IMU 数据，即使在快速运动、噪声较大或存在退化的杂乱环境中，也能实现稳健导航。本软件包解决了许多关键问题：

1. 用于里程计优化的快速迭代卡尔曼滤波器；
2. 可在大多数相对稳定的环境中自动完成初始化；
3. 通过并行 KD-Tree 搜索降低计算量。

## FAST-LIO 2.0（2021-07-05 更新）
<!-- ![image](doc/real_experiment2.gif) -->
<!-- [![Watch the video](doc/real_exp_2.png)](https://youtu.be/2OvjGnxszf8) -->
<div align="left">
<img src="doc/real_experiment2.gif" width=49.6% />
<img src="doc/ulhkwh_fastlio.gif" width = 49.6% >
</div>

**相关视频：**[FAST-LIO2](https://youtu.be/2OvjGnxszf8)、[FAST-LIO1](https://youtu.be/iYCY6T79oNU)

**处理流程：**
<div align="center">
<img src="doc/overview_fastlio2.svg" width=99% />
</div>

**新增功能：**

1. 使用 [ikd-Tree](https://github.com/hku-mars/ikd-Tree) 进行增量建图，速度更快，激光雷达频率可超过 100 Hz。
2. 对原始激光雷达点进行直接里程计（扫描到地图匹配），可以禁用特征提取，精度更高。
3. 由于不要求特征提取，FAST-LIO2 支持多种激光雷达，包括旋转式（Velodyne、Ouster）和固态式（Livox Avia、Horizon、MID-70）激光雷达，也可以方便地扩展支持其他型号。
4. 支持外部 IMU。
5. 支持基于 ARM 的平台，包括 Khadas VIM3、Nvidia TX2 和 Raspberry Pi 4B（8 GB 内存）。

**相关论文：**

[FAST-LIO2：快速直接激光雷达-惯性里程计](doc/Fast_LIO_2.pdf)

[FAST-LIO：基于紧耦合迭代卡尔曼滤波器的快速、鲁棒激光雷达-惯性里程计软件包](https://arxiv.org/abs/2010.08196)

**贡献者**

[Wei Xu 徐威](https://github.com/XW-HKU)，[Yixi Cai 蔡逸熙](https://github.com/Ecstasy-EC)，[Dongjiao He 贺东娇](https://github.com/Joanna-HE)，[Fangcheng Zhu 朱方程](https://github.com/zfc-zfc)，[Jiarong Lin 林家荣](https://github.com/ziv-lin)，[Zheng Liu 刘政](https://github.com/Zale-Liu)，[Borong Yuan](https://github.com/borongyuan)

<!-- <div align="center">
    <img src="doc/results/HKU_HW.png" width = 49% >
    <img src="doc/results/HKU_MB_001.png" width = 49% >
</div> -->

## 1. 环境要求
### 1.1 **Ubuntu** 与 **ROS**
**Ubuntu >= 16.04**

对于 **Ubuntu 18.04 或更高版本**，系统自带的 PCL 和 Eigen 即可使 FAST-LIO 正常运行。

ROS    >= Melodic。[ROS 安装说明](http://wiki.ros.org/ROS/Installation)

### 1.2 **PCL && Eigen**
PCL    >= 1.8，请参考 [PCL 安装说明](http://www.pointclouds.org/downloads/linux.html)。

Eigen  >= 3.3.4，请参考 [Eigen 安装说明](http://eigen.tuxfamily.org/index.php?title=Main_Page)。

### 1.3 **livox_ros_driver**
请参考 [livox_ros_driver 安装说明](https://github.com/Livox-SDK/livox_ros_driver)。

*说明：*

- 由于 FAST-LIO 首先需要支持 Livox 系列激光雷达，因此在运行任何 FAST-LIO 启动文件前，必须安装并 **source** livox_ros_driver。
- source 的最简单方法是在 ~/.bashrc 文件末尾添加：source $Livox_ros_driver_dir$/devel/setup.bash。其中 $Livox_ros_driver_dir$ 是 livox ros driver 工作空间目录；如果完全按照 Livox 官方文档操作，该目录通常是 ws_livox。

## 2. 编译
如果希望使用 Docker 容器运行 FAST-LIO2，请先在电脑上安装 Docker。
请参考 [Docker 安装说明](https://docs.docker.com/engine/install/ubuntu/)。

### 2.1 Docker 容器
在 Linux 中，可以使用以下命令创建一个任意名称的脚本：

~~~
touch <your_custom_name>.sh
~~~

将以下代码放入 <your_custom_name>.sh：

~~~
#!/bin/bash
mkdir docker_ws
# 在 Docker 中运行带 GUI 支持的 ROS Kinetic

# 允许本机 X Server 访问
xhost +local:

# 容器名称
CONTAINER_NAME="fastlio2"

# 运行 Docker 容器
docker run -itd \
  --name=$CONTAINER_NAME \
  --user mars_ugv \
  --network host \
  --ipc=host \
  -v /home/$USER/docker_ws:/home/mars_ugv/docker_ws \
  --privileged \
  --env="QT_X11_NO_MITSHM=1" \
  --volume="/etc/localtime:/etc/localtime:ro" \
  -v /dev/bus/usb:/dev/bus/usb \
  --device=/dev/dri \
  --group-add video \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  --env="DISPLAY=$DISPLAY" \
  kenny0407/marslab_fastlio2:latest \
  /bin/bash
~~~

执行以下命令，为脚本添加可执行权限：

~~~
sudo chmod +x <your_custom_name>.sh
~~~

执行以下命令下载镜像并创建容器：

~~~
./<your_custom_name>.sh
~~~

*脚本说明：*

- 上面的 docker run 命令会使用 Docker Hub 中的镜像创建带标签的容器。镜像下载时间取决于网络速度。
- 该命令还会创建一个名为 docker_ws 的工作空间，作为 Docker 容器与主机之间的共享目录。如果要运行 rosbag 示例，需要先在主机上下载 rosbag 文件并放入 docker_ws 目录。
- 随后，Docker 容器内的同名目录会接收到该文件，便可在容器中直接播放。
- 本示例让 Docker 容器与主机共享网络。因此，在主机或容器内执行 rostopic list 时，看到的输出相同。

### 2.2 从源码编译
克隆仓库并执行 catkin_make：

~~~
    cd ~/$A_ROS_DIR$/src
    git clone https://github.com/hku-mars/FAST_LIO.git
    cd FAST_LIO
    git submodule update --init
    cd ../..
    catkin_make
    source devel/setup.bash
~~~

- 编译前记得先 source livox_ros_driver（参见 1.3 **livox_ros_driver**）。
- 如果使用自定义编译的 PCL，请将以下内容添加到 ~/.bashrc：

~~~
export PCL_ROOT={CUSTOM_PCL_PATH}
~~~

## 3. 直接运行
注意：

A. 请确保 IMU 与激光雷达**已经同步**，这非常重要。

B. 警告信息 Failed to find match for field 'time'. 表示 rosbag 文件中缺少每个激光雷达点的时间戳。这对正向传播和反向传播非常重要。

C. 如果外参已知，建议将 extrinsic_est_en 设置为 false。关于外参初始化，请参考我们的最新工作：[**Robust Real-time LiDAR-inertial Initialization**](https://github.com/hku-mars/LiDAR_IMU_Init)。

### 3.1 Avia
按照 [Livox-ros-driver 安装说明](https://github.com/Livox-SDK/livox_ros_driver) 将 Livox Avia 激光雷达连接到电脑，然后执行：

~~~
    cd ~/$FAST_LIO_ROS_DIR$
    source devel/setup.bash
    roslaunch fast_lio mapping_avia.launch
    roslaunch livox_ros_driver livox_lidar_msg.launch
~~~

- 对于 Livox 系列激光雷达，FAST-LIO 只支持由 livox_lidar_msg.launch 采集的数据，因为只有 livox_ros_driver/CustomMsg 数据结构提供每个激光雷达点的时间戳，而时间戳对运动畸变校正非常重要。目前 livox_lidar.launch 无法提供该信息。
- 如果要更改帧率，请在编译 livox_ros_driver 软件包之前，修改 [livox_ros_driver](https://github.com/Livox-SDK/livox_ros_driver) 的 [livox_lidar_msg.launch](https://github.com/Livox-SDK/livox_ros_driver/blob/master/livox_ros_driver/launch/livox_lidar_msg.launch) 中的 **publish_freq** 参数。

### 3.2 使用外部 IMU 的 Livox 系列激光雷达
mapping_avia.launch 理论上支持 MID-70、MID-40 或其他 Livox 系列激光雷达，但运行前需要设置一些参数。

编辑 config/avia.yaml，设置以下参数：

1. 激光雷达点云话题名：lid_topic
2. IMU 话题名：imu_topic
3. 平移外参：extrinsic_T
4. 旋转外参：extrinsic_R（仅支持旋转矩阵）

- FAST-LIO 中的外参定义为：激光雷达在 IMU 机体坐标系中的位姿（位置和旋转矩阵），即 IMU 为基准坐标系。具体参数可在设备官方手册中找到。
- FAST-LIO 为 Livox 激光雷达提供了非常简单的软件时间同步功能。将 time_sync_en 设置为 true 可开启该功能，但**仅当确实无法进行硬件时间同步时才应开启**，因为软件同步无法保证精度。

### 3.3 Velodyne 或 Ouster（以 Velodyne 为例）

步骤 A：运行前设置

编辑 config/velodyne.yaml，设置以下参数：

1. 激光雷达点云话题名：lid_topic
2. IMU 话题名：imu_topic（内置或外置 IMU 均可，6 轴或 9 轴均可）
3. 根据 PointCloud2 话题中 time（Velodyne）或 t（Ouster）字段的**时间单位**设置 timestamp_unit
4. 线数（已测试 16、32 和 64 线，尚未测试 128 线及以上）：scan_line
5. 平移外参：extrinsic_T
6. 旋转外参：extrinsic_R（仅支持旋转矩阵）

- FAST-LIO 中的外参定义为：激光雷达在 IMU 机体坐标系中的位姿（位置和旋转矩阵），即 IMU 为基准坐标系。

步骤 B：运行：

~~~
    cd ~/$FAST_LIO_ROS_DIR$
    source devel/setup.bash
    roslaunch fast_lio mapping_velodyne.launch
~~~

步骤 C：运行激光雷达的 ROS 驱动，或播放 rosbag。

### 3.4 MARSIM 仿真器

安装 MARSIM：https://github.com/hku-mars/MARSIM，然后按以下方式运行：

~~~
cd ~/$MARSIM_ROS_DIR$
roslaunch test_interface single_drone_avia.launch
~~~

随后运行 FAST-LIO：

~~~
roslaunch fast_lio mapping_marsim.launch
~~~

### 3.5 保存 PCD 文件

将启动文件中的 pcd_save_enable 设置为 1。FAST-LIO 终止后，所有扫描（在全局坐标系中）会累积并保存到 FAST_LIO/PCD/scans.pcd。可以使用 pcl_viewer scans.pcd 查看点云。

* pcl_viewer 使用提示：*

- pcl_viewer 运行时按键盘上的 1、2、3、4、5，可以切换显示内容或着色方式：

~~~
    1：全部随机
    2：X 值
    3：Y 值
    4：Z 值
    5：强度
~~~

## 4. Rosbag 示例
### 4.1 Livox Avia Rosbag
<div align="left">
<img src="doc/results/HKU_LG_Indoor.png" width=47% />
<img src="doc/results/HKU_MB_002.png" width = 51% >
</div>

文件可从 [Google Drive](https://drive.google.com/drive/folders/1CGYEJ9-wWjr8INyan6q1BZz_5VtGB-fP?usp=sharing) 下载。

运行：

~~~
roslaunch fast_lio mapping_avia.launch
rosbag play YOUR_DOWNLOADED.bag
~~~

### 4.2 Velodyne HDL-32E Rosbag

**NCLT 数据集：**原始 bin 文件可从[这里](http://robots.engin.umich.edu/nclt/)获取。

我们提供了 [Rosbag 文件](https://drive.google.com/drive/folders/1blQJuAB4S80NwZmpM6oALyHWvBljPSOE?usp=sharing) 和[生成 Rosbag 文件的 Python 脚本](https://drive.google.com/file/d/1QC9IRBv2_-cgo_AEvL62E1ml1IL9ht6J/view?usp=sharing)：python3 sensordata_to_rosbag_fastlio.py bin_file_dir bag_name.bag

运行：

~~~
roslaunch fast_lio mapping_velodyne.launch
rosbag play YOUR_DOWNLOADED.bag
~~~

## 5. 在无人机上的实现
为了验证 FAST-LIO 在实际移动机器人中的鲁棒性和计算效率，我们制作了一架小型四旋翼无人机。它搭载具有 70 度视场角的 Livox Avia 激光雷达，以及一台配备 1.8 GHz Intel i7-8550U CPU 和 8 GB 内存的 DJI Manifold 2-C 机载计算机，如下图所示。

该无人机的主体结构通过 3D 打印（铝或 PLA）制作，.stl 文件将在未来开源。

<div align="center">
    <img src="doc/uav01.jpg" width=40.5% >
    <img src="doc/uav_system.png" width=57% >
</div>

## 6. 致谢

感谢 LOAM（J. Zhang 和 S. Singh，《LOAM：实时激光雷达里程计与建图》）、[Livox_Mapping](https://github.com/Livox-SDK/livox_mapping)、[LINS](https://github.com/ChaoqinRobotics/LINS---LiDAR-inertial-SLAM) 以及 [Loam_Livox](https://github.com/hku-mars/loam_livox) 项目。
