# smallcar_design_26_12 · FW-mid 小车设计

基于 Ubuntu 22.04 和 ROS 2 Humble 的 FW-mid 实车工作空间。镭神 C32 激光雷达提供建图和避障用的扫描，有行 H30 惯导和 CAN 轮速提供里程计，Astra Mini S 提供 RGB、深度图和深度点云。**当前 SLAM 和 Nav2 使用 C32 数据，不依赖相机深度点云。**

![RViz2 中的 FW-mid 车体、雷达和传感器安装模型，摘自《小车设计》](docs/images/fw-mid-rviz.png)

## 快速开始

以下命令从仓库根目录执行。先准备好 ROS 2 Humble、`colcon` 和已初始化的 `rosdep`。Astra 驱动还需要 `libuvc`、`libglog` 的开发文件；导航需要 `spatio_temporal_voxel_layer`（STVL）插件。

```bash
source /opt/ros/humble/setup.bash
sudo apt install libuvc-dev libgoogle-glog-dev
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

启动前核对[雷达网络配置](src/lslidar_driver/params/lslidar_cx.yaml)和[设备配置](src/robot_bringup/config/sensors.yaml)：C32 默认地址为 `192.168.1.200`，H30 使用 `/dev/wheeltec_IMU`（460800 波特），底盘使用 `can0`，Astra 按序列号选择。换车或换相机时不要直接沿用这些值。

| 用途 | 命令（每个新终端先加载上述 ROS 和工作空间环境） |
| --- | --- |
| 只检查传感器和模型，不启动 CAN 底盘、EKF 或速度转换器 | `ros2 launch robot_bringup start_car.launch.py chassis:=false converter:=false` |
| 完整实车启动（确认底盘可以接收指令后使用） | `ros2 launch robot_bringup start_car.launch.py` |
| 建图：保持完整实车启动，在另一终端运行 | `ros2 launch robot_bringup mapping.launch.py` |
| 保存新地图（示例名，避免覆盖已有地图） | `ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/my_map"` |
| 导航：结束建图，保留实车启动，加载仓库自带地图 | `ros2 launch robot_bringup navigation.launch.py map:="$PWD/maps/110zbs.yaml"` |

前两行是二选一的启动方式；不要同时运行两份整车节点。建图和导航也是两种独立模式。导航时请选择与现场匹配的地图，并为 AMCL 设置初始位姿。

## 1. 点云过滤：去掉车身回波

```text
C32 → /cx/lslidar_point_cloud_raw → lidar_self_filter → /cx/lslidar_point_cloud
                                                         ├─ cloud_to_scan → /scan → SLAM / Nav2
                                                         └─ Nav2 STVL：清除旧障碍
```

[自过滤节点](src/robot_bringup/src/self_filter.cpp)用雷达安装外参将点换算到 `base_link`，剔除落入车体包围盒的回波，而不是按半径把车旁的点全部删掉。保留点的强度、线号和相对时间等字段不变。改变雷达或车架安装位置时，应同时核对 [URDF](src/robot_bringup/model/fw_mid.urdf) 和[过滤器的 `lidar_xyz`、`lidar_rpy`、`body_boxes`](src/lslidar_driver/params/lslidar_cx.yaml)。

## 2. 时间同步：区分丢帧、到达抖动和采集偏移

| 问题 | 工程处理 | 《小车设计》中的实车录包结果 |
| --- | --- | --- |
| Astra 深度数据丢帧 | 深度图和深度点云使用 Reliable QoS（配置值为 `default`）；彩色图仍使用 `sensor_data` | 深度点云约从 16 FPS 恢复到 30 FPS |
| 同机接收抖动 | [Fast DDS 配置](src/robot_bringup/config/fastdds.xml)启用本机共享内存（SHM） | 停车复测中，点云最长接收间隔约从 338 ms 降到 40 ms |
| 传感器时间戳偏移 | 相对 C32 扫描中点补偿 Astra 深度 −39 ms、H30 −8.3 ms；CAN 反馈保留原始时间戳 | 该段运动录包中，两路补偿后的整段拟合偏差均约在 1 ms 以内 |

[Chrony 配置](chrony-robot.conf)用于车载主机经 Wi-Fi 与 NTP 服务器对时；它不等于传感器硬件同步，也不消除采集和传输延迟。部署前应核对 `bindacqdevice` 的网卡名，部署后可用 `chronyc tracking` 和 `timedatectl show -p NTPSynchronized` 检查。以上数值来自特定录包，不是逐帧误差上限。

## 3. 整车启动、标定与里程计

当前入口是 [`start_car.launch.py`](src/robot_bringup/launch/start_car.launch.py)。它总是启动模型发布、C32 驱动、自过滤、点云转二维扫描和 H30 驱动。`camera`、`chassis`、`converter`、`visualize` 默认均为 `true`，分别控制 Astra、CAN 底盘和 EKF、`/cmd_vel` → `/ctrl_cmd` 转换、整车 RViz。额外的 C32 专用 RViz 窗口由 `rviz` 控制，默认关闭。**当前入口没有 `enable_commands` 开关**；只想观察传感器时请使用上面的无底盘命令。

### 标定与 TF

车体轴为前 X、左 Y、上 Z。`base_link` 比 `base_footprint` 高 0.12 m。模型固定关节由 `robot_state_publisher` 发布；相机内部光学坐标由 Astra 驱动发布，不在 URDF 中重复定义。

```text
odom                              ← EKF 动态发布
└── base_footprint
    └── base_link
        ├── laser_scan            ← 与车体轴平行的虚拟扫描坐标系
        └── laser_link            ← C32
            ├── imu_link          ← H30
            └── camera_link       ← Astra，下面再接彩色和深度光学坐标系
```

C32 安装姿态由地面、前方和侧方平面诊断；H30 外参结合静止重力、运动段陀螺仪与 C32 点云配准估计。[外参记录](sensors/extrinsics.yaml)保留了来源和验收状态，**模型正在使用的候选值不等于已通过正式标定验收**。Astra 的 [RGB 内参预览](sensors/calibration/astra_rgb_preview.yaml)来自 3 份录包、156 个 ChArUco 视角，分辨率 640×480，训练重投影 RMS 为 0.405 像素；默认启动未加载这组新内参。

### EKF 融合

[二维 EKF 配置](src/robot_bringup/config/sensors.yaml)以 30 Hz 发布 `/odometry/filtered` 和 `odom → base_footprint`。CAN 轮速提供前向速度 `vx`、无侧移约束 `vy=0` 和偏航角速度 `wz`；H30 只参与 `wz` 更新。两者偏航角速度方差分别为 0.0025 和 0.0004 (rad/s)²，因此 EKF 在这一项更信任 H30。

**与 PDF 示例的区别：**当前 EKF 不直接订阅 `/imu/data_raw`。建图或导航入口会启动 [`drift_corrector`](src/robot_bringup/src/drift_corrector.py)，它利用停车段估计陀螺仪零偏，并发布 `/imu/data_corrected`。只运行整车入口时，不会自动启动这个校正节点。RViz 默认固定在 `base_footprint`；改为 `odom` 可观察车模随里程计移动。

## 4. SLAM 建图

[`mapping.launch.py`](src/robot_bringup/launch/mapping.launch.py)在真机时间下启动 `slam_toolbox` 在线异步建图。默认[参数](src/robot_bringup/config/slam.yaml)使用 Ceres 求解器，订阅 `/scan`，以 `base_footprint` 为车体坐标系，输出分辨率为 0.05 m/格的地图。测试扫描匹配或回环参数时，可以传 `slam_params_file:=/绝对路径/slam.yaml`，而不改仓库默认值。已有地图及对应 PGM 文件在 [`maps/`](maps/)。

## 5. Nav2 导航与障碍更新

[`navigation.launch.py`](src/robot_bringup/launch/navigation.launch.py)加载指定地图、启动 AMCL 和 Nav2，并将 `/odom` 重映射到 `/odometry/filtered`。主要改动在[代价地图配置](src/robot_bringup/config/nav2.yaml)：二维扫描用来**标记**障碍，三维雷达视场用来**清除**旧障碍。

| 配置 | 局部代价地图 | 全局代价地图 |
| --- | --- | --- |
| 插件 | STVL → 膨胀层 | 静态地图层 → STVL → 膨胀层 |
| 更新 / 发布频率 | 5 / 2 Hz | 5 / 1 Hz |
| 标记与清除 | `/scan` 仅标记（2.5 m）；`/cx/lslidar_point_cloud` 仅清除 | 同局部配置，不用三维点云标记新障碍 |

STVL 体素边长为 0.05 m。未被重新标记的体素按线性模型衰减（`decay_model: 0`、`voxel_decay: 1.0`，基础时间约 1 秒）；C32 视场内会加速清除。全局地图的 5 Hz 是**内部更新频率**，完整地图发布仍为 1 Hz。

硬件手册、安装图、CAD 和标定诊断见[传感器资料索引](sensors/README.md)。`sensors/` 是资料与快照，实际启动参数以 `src/` 下的配置为准；`build/`、`install/` 和 `log/` 是本地生成目录，不随仓库上传。
