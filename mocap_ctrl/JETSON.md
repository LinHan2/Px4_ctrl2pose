# 自制四旋翼的 Jetson 与 PX4 真机联调

真机和本机仿真共用 Prometheus 位置外环和 ROS 2 消息。真机由 Jetson 运行 `mocap_px4`、MAVROS 和控制器，飞控运行 PX4。工作站可运行 RViz2 查看 Jetson 的数据。已有仿真和本机台架测试记录，实际机体的标定、融合和接管需现场验收。 [工作空间与台架启动](README.md) · [本机仿真说明](SIMULATION.md)

## 1. 确认机载环境

在 Jetson 上读取型号、架构、系统及 L4T 版本。在 QGroundControl 的 MAVLink Console 执行 `ver all`，记录飞控型号、PX4 固件版本并导出参数备份。

```bash
tr -d '\0' </proc/device-tree/model
printf '\n'
uname -m
cat /etc/os-release
cat /etc/nv_tegra_release
ls /opt/ros
dpkg-query -W nvidia-l4t-core
```

| Jetson 实际系统 | ROS 2 构建目标 |
| --- | --- |
| Ubuntu 22.04 ARM64，例如 JetPack 6.x | Humble，与本机仿真的发行版一致 |
| Ubuntu 24.04 ARM64，例如支持该型号的 JetPack 7.x | Jazzy，在 Jetson 上重新编译并验收接口 |
| Ubuntu 20.04 或更早 | 依据该型号支持的 JetPack、容器和 ROS 2 环境先核对可行性 |

兼容性以设备实际的 Ubuntu 版本为准，刷机能力以 NVIDIA 的板卡型号支持列表为准。 [NVIDIA JetPack 版本归档](https://developer.nvidia.com/embedded/jetpack-archive) · [ROS Humble 安装平台](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst) · [ROS Jazzy 安装平台](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

在 Jetson 按 [工作空间首页的构建步骤](README.md#在-jetson-上构建) 克隆仓库、安装依赖并编译 `mocap_px4` 及其依赖。机上使用 `~/Px4_ctrl2pose/mocap_ctrl`，这台工作站已有的工作空间位于 `~/Desktop/UAV/mocap_ctrl`。每个 Jetson 终端先加载 ROS 环境，以下示例对应 Ubuntu 22.04 / Humble。

```bash
cd ~/Px4_ctrl2pose/mocap_ctrl
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 pkg prefix mavros
ros2 pkg prefix mavros_extras
```

MAVROS 的 `vision_pose` 插件来自 `mavros_extras`。准备好 MAVROS 所需的 GeographicLib 数据集。联调时让 Jetson 与 CMTracker 局域网可达。地面 RViz 与 Jetson 应使用相同 ROS 域并允许局域网发现。曾运行仿真命令的终端可能保留 `ROS_DOMAIN_ID=59` 和 `ROS_LOCALHOST_ONLY=1`，建议为真机另开终端并核对这些变量。 [MAVROS 安装和启动](https://github.com/mavlink/mavros/blob/ros2/mavros/README.md) · [MAVROS Extras 插件](https://index.ros.org/p/mavros_extras/)

## 2. 拆桨验证飞控链路

1. **先用 PX4 的 USB 数据口。** 飞机保持未解锁，Jetson 用 USB 连接飞控，在 `/dev/serial/by-id/` 识别持久设备名，再核对当前用户的串口访问权限。让 MAVROS 独占这个串口，QGC 可用另一条链路查看飞控。
2. 验证安装版本的启动参数，用 MAVROS 的 PX4 启动文件连接已识别的设备。启动后用 `/mavros/state` 验收 `connected: true` 和 `armed: false`。使用 ROS 命名空间时，以下话题会带相应前缀。

```bash
ls -l /dev/serial/by-id/
ros2 launch mavros px4.launch --show-args
ros2 topic echo /mavros/state --once
ros2 topic list -t
```

启动命令形如 `ros2 launch mavros px4.launch fcu_url:="$FCU_URL"`，其中 `FCU_URL` 填写已确认的设备与速率。MAVROS 示例中的 USB 串口默认是 `/dev/ttyACM0:57600`。 [MAVROS 连接格式](https://github.com/mavlink/mavros/blob/ros2/docs/connection_urls.md) · [PX4 启动文件](https://github.com/mavlink/mavros/blob/ros2/mavros/launch/px4.launch)

3. **USB 台架通过后再接机上 UART。** 按实际飞控和 Jetson 载板文档核对端口与电平。PX4 的 `TELEM2` 常用于机载机，选择对应的 `MAV_X_CONFIG`、`MAV_X_MODE` 和 `SER_TEL2_BAUD`，让 Jetson 串口速率和 PX4 一致。核对 TX/RX/GND、是否启用 RTS/CTS 和电源接法。电平不同需使用匹配的转换模块，首次可用有明确电平规格的 USB 转串口设备。换线后重验心跳、状态和定位流。 [PX4 机载机接线](https://docs.px4.io/main/en/companion_computer/pixhawk_companion) · [PX4 MAVLink 端口配置](https://docs.px4.io/main/en/peripherals/mavlink_peripherals)

## 3. 标定 body5 并验证 PX4 融合

1. 在 Jetson 启动 [CMTracker 接收](MOCAP.md)，验证 `/vrpn_mocap/MCServer/pose_id_5`。确认 `body5` 刚性固定在这架飞机上，并现场核对 CMTracker 的 VRPN 单位。若为毫米，仅对位置乘 `0.001`，四元数保持无量纲。沿用实验室地址时执行 `ros2 launch ./mocap.launch.yaml server:=192.168.31.47 port:=3883`。
2. 标定动捕世界到实验场 ENU 世界的原点和平移、旋转，再标定标记体到机体 FLU 参考点的刚体变换。先缩放原始位置，再组合两个坐标变换组成机体的米制位姿。在台架上沿已知的轴搬动一段实测距离，抬高飞机并转动机头，核对位置、偏航和轴符号。标记安装偏移由适配器或 EKF2 补偿其中一处。
3. 将现场参数填入机体专用的 `hardware.yaml` 并确认 `calibration_confirmed`。关闭单独运行的 VRPN 接收器，再按 [台架启动步骤](README.md#拆桨核对动捕与飞控) 运行 `mocap_px4 bench.launch.py`。其中的 `vision_adapter` 以 Best Effort 订阅原始动捕，将同一个米制 ENU/FLU 位姿发布到 `/uav1/prometheus/vision_pose` 和 `/mavros/vision_pose/pose`。它保留接收器时间戳并过滤超时、重复或倒序的时间戳。VRPN 节点记录本机收到数据的时间，因此遮挡试验也要检查厂商是否重复发送旧位置并测量实际延迟。 [动捕接收源码](src/vrpn_mocap/src/tracker.cpp) · [位姿适配器](src/mocap_px4/scripts/vision_adapter) · [MAVROS Vision Pose 插件](https://github.com/mavlink/mavros/blob/ros2/mavros_extras/src/plugins/vision_pose_estimate.cpp)
4. 以当前固件的 PX4 手册为准核对 EKF2 外部位置融合。较新的固件使用 `EKF2_EV_CTRL` 选择融合维度，按高度基准和实测时延检查 `EKF2_HGT_REF` 与 `EKF2_EV_DELAY`。较旧固件按对应版本文档检查 `EKF2_AID_MASK`、`EKF2_HGT_MODE` 等配置。这个方案使用 MAVROS Vision Pose 路径，以 MAVLink `VISION_POSITION_ESTIMATE` 进入 PX4 的 `vehicle_visual_odometry`，由 MAVROS 处理 ENU/FLU 到 NED/FRD。 [PX4 外部定位与融合](https://docs.px4.io/main/en/ros/external_position_estimation) · [PX4 v1.13 外部定位](https://docs.px4.io/v1.13/en/ros/external_position_estimation)

在 QGC 的 MAVLink Console 使用本固件可用的 `listener` 话题检查实际融合。比如较新版本可看 `vehicle_visual_odometry` 收包、`estimator_aid_src_ev_pos` 的 `fused`、`estimator_status_flags` 的 `cs_ev_pos`，以及 `vehicle_local_position` 是否随手搬的飞机移动。选用外部 Z 或偏航时，也需分别验收对应融合状态。ROS 上同时记录原始动捕、标准化位姿和 PX4 本地估计，比较方向、延迟、抖动及遮挡后的行为。确认 PID 所用世界系和任务设定点共用经校验的坐标变换。 [PX4 外部定位验收](https://docs.px4.io/main/en/ros/external_position_estimation)

## 4. 接上 Prometheus PID

台架启动默认 `allow_output: false`。手搬飞机时可以比较动捕、飞控估计、PID 目标和计算出的姿态。

| 环节 | 工作空间中的接口 |
| --- | --- |
| 位姿标定 | `vision_adapter` 将原始刚体数据转换为米制 `PoseStamped`，同时发布到 `/uav1/prometheus/vision_pose` 与 `/mavros/vision_pose/pose` |
| 飞控状态 | `vehicle_adapter` 读取 `/mavros/state`、`/mavros/estimator_status`、`/mavros/local_position/pose`、`/mavros/local_position/velocity_local` 和标定后的动捕，发布 `/uav1/prometheus/state` |
| 位置任务与姿态 | 适配器校验 `/uav1/prometheus/command`，将接受的任务交给 `/uav1/prometheus/controller_command`。PID 在 `/uav1/prometheus/attitude_target` 返回带任务编号的姿态与归一化推力。实际输出获授权后，适配器向 `/mavros/setpoint_raw/attitude` 发送匹配的设定点 |

在工作空间目录执行 `rviz2 -d ./flight.rviz`。三色坐标轴显示 `/uav1/prometheus/vision_pose`，箭头显示 `/uav1/prometheus/target`，地面网格每格为 0.25 m。飞控自己的位置估计可直接查看 `/mavros/local_position/pose`。 [真机 RViz2 配置](flight.rviz)

- 检查 MAVROS 报告的 `map` 位姿与标定后的 `world` 有相同原点、轴向和航向。适配器从 `velocity_local` 读取世界系速度，合并飞控心跳、估计状态和新鲜动捕判断 `odom_valid`。外部定位的实际融合仍应从 PX4 核对。 [真机适配器](src/mocap_px4/scripts/vehicle_adapter) · [MAVROS 本地位置源码](https://github.com/mavlink/mavros/blob/ros2/mavros/src/plugins/local_position.cpp)
- 真机配置使用固定悬停推力。示例 `hover_throttle: 0.5` 用于台架。用机体实测值检查悬停推力、倾角限制和增益，并核对 MAVROS 的 `thrust_scaling`。仿真的在线推力估计依赖对齐时间的 IMU 比力、已发送推力和离地状态。当前真机适配器仅支持固定推力路径。 [仿真推力模型](SIMULATION.md#选择推力模型) · [MAVROS 姿态设定点源码](https://github.com/mavlink/mavros/blob/ros2/mavros/src/plugins/setpoint_raw.cpp)
- 模式、解锁、起降与中止由飞手负责。按项目首页的实机交接条件核对 `world_alignment_confirmed`、`allow_output`、授权服务和悬停任务。适配器撤销输出后，飞控执行预先验收的模式与失联保护。`LAND` 在真机接口中释放外部控制，实际降落由飞手选择 PX4 模式。 [实机交接](README.md#实机交接) · [PX4 Offboard](https://docs.px4.io/main/en/flight_modes/offboard) · [PX4 失效保护](https://docs.px4.io/main/en/config/safety)

## 5. 实验顺序

1. **拆桨，先看定位。** 连接 Jetson 和飞控，手搬、转向、抬高飞机，检查 PX4 实际融合，比较飞控估计和 RViz 中的标定位姿。人为遮挡动捕、断开串口，分别检查位置丢失与 Offboard 链路丢失的处理，确认定位恢复后等待人工指令。
2. **拆桨，再看控制。** 送短距离位置目标，比较实际位姿、目标位姿、输出姿态和推力方向。在与真机一致的模式配置下验证人工接管和保护，保存 rosbag 和 PX4 ULog 复核。
3. **最后短时试飞。** 在允许试飞、清场且有人负责遥控接管的场地，先验证本机 PX4 基础飞行和人工接管，再验证短时低高度定点，稳定后做单轴小范围移动并降落，复盘记录后逐步扩大范围。

开始真机实施前记录 Jetson 型号与 Ubuntu 版本、PX4 飞控型号及固件版本、计划使用的 USB 或 TELEM 链路，以及 VRPN 动捕坐标和刚体安装位置。这些信息决定串口设备、编译发行版、桥接参数和融合设置。
