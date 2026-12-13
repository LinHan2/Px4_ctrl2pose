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

### 把已提交的源码送到 Jetson

GitHub 已同步时，可按[项目首页](README.md#在-jetson-上构建)克隆。若 Jetson 只能连实验室有线网，或 GitHub 暂未同步，可用 Git bundle 传同一份提交。以下命令在工作站的仓库根目录执行。将生成的文件通过 U 盘或已连通的 SSH 复制到 Jetson 主目录。

```bash
cd ~/Desktop/UAV
git bundle create ~/Px4_ctrl2pose.bundle main
git rev-parse --short main
```

首次在 Jetson 上从文件克隆。已有同名仓库时，进入该仓库执行 `git fetch ~/Px4_ctrl2pose.bundle main` 和 `git merge --ff-only FETCH_HEAD`。若本地有分叉，Git 会停止以保留本地提交。

```bash
cd ~
git clone -b main ~/Px4_ctrl2pose.bundle ~/Px4_ctrl2pose
git -C ~/Px4_ctrl2pose rev-parse --short HEAD
```

确认两端提交号相同，再在 Jetson 本机编译。该文件包含已提交的源码和文档。ROS、MAVROS 等系统依赖需从机上的软件源安装，或预先备齐。

### 在 Jetson 原生构建和检查入口

以下步骤面向 Ubuntu 22.04 ARM64 和 Humble。系统已配置 ROS 软件源时，可通过 `sudo apt install ros-humble-ros-base ros-dev-tools` 安装基础环境。首次使用 rosdep 时，如尚无默认源，先执行 `sudo rosdep init`，再以普通用户执行 `rosdep update`。 [ROS Humble 安装说明](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst)

```bash
cd ~/Px4_ctrl2pose/mocap_ctrl
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/mocap_px4 src/prometheus_msgs src/prometheus_pid src/vrpn_mocap \
  --ignore-src --rosdistro humble -y
colcon build --symlink-install --packages-up-to mocap_px4
source install/local_setup.bash
ros2 pkg prefix mavros
ros2 pkg prefix mavros_extras
ros2 pkg executables mocap_px4
ros2 launch mocap_px4 bench.launch.py --show-args
colcon test --packages-select prometheus_pid mocap_px4 --return-code-on-test-failure
colcon test-result --verbose
```

真机入口会编译 `vrpn_mocap`、`prometheus_msgs`、`prometheus_pid`、`mocap_px4` 四个包。检查输出中能找到 `vision_adapter` 和 `vehicle_adapter`，并看到启动参数 `server`、`port`、`config`。每开一个新终端，都要加载 Humble 和本工作空间的 `install/local_setup.bash`。

MAVROS 的 `vision_pose` 插件来自 `mavros_extras`。新装 MAVROS 后，在已加载 Humble 的终端运行 `sudo "$(ros2 pkg prefix mavros)/lib/mavros/install_geographiclib_datasets.sh"` 安装 GeographicLib 数据集。 [MAVROS 安装和启动](https://github.com/mavlink/mavros/blob/ros2/mavros/README.md) · [MAVROS Extras 插件](https://index.ros.org/p/mavros_extras/)

Jetson 需要能访问 CMTracker 的 VRPN 服务。工作站通过有线网 SSH 登录 Jetson 只验证这两台机器之间的连接。若在工作站运行 RViz2 查看 Jetson 的话题，两端各终端应使用同一 `ROS_DOMAIN_ID`，并设 `ROS_LOCALHOST_ONLY=0`。本项目仿真使用域 59，台架可另选实验室空闲域。在 Jetson 用 `ip route get <动捕服务器IP>` 查看发往动捕主机的网卡，再用下文的 body5 消息确认数据实际到达。

## 2. 拆桨验证飞控链路

1. **先用 PX4 的 USB 数据口。** 飞机保持未解锁，Jetson 用 USB 连接飞控，在 `/dev/serial/by-id/` 识别持久设备名，再核对当前用户的串口访问权限。让 MAVROS 独占这个串口，QGC 可用另一条链路查看飞控。
2. 验证安装版本的启动参数，用 MAVROS 的 PX4 启动文件连接已识别的设备。启动后用 `/mavros/state` 验收 `connected: true` 和 `armed: false`。使用 ROS 命名空间时，以下话题会带相应前缀。

```bash
ls -l /dev/serial/by-id/
ros2 launch mavros px4.launch --show-args
# USB 示例。根据上方输出填写本机设备及波特率
export FCU_URL=/dev/ttyACM0:57600
ros2 launch mavros px4.launch fcu_url:="$FCU_URL"
```

保持 MAVROS 运行，在第二个已加载环境的终端检查飞控心跳。 [MAVROS 连接格式](https://github.com/mavlink/mavros/blob/ros2/docs/connection_urls.md) · [PX4 启动文件](https://github.com/mavlink/mavros/blob/ros2/mavros/launch/px4.launch)

```bash
ros2 topic echo /mavros/state --once
ros2 topic list -t
```

再检查位置和速度两条消息头。项目默认要求两者都是 `map`，其中 `velocity_local` 的线速度应为世界系 ENU。MAVROS 2.16.0 将 ENU 线速度装入消息，却使用 `tf.child_frame_id` 标记速度，默认显示 `base_link`。在该配置下，本项目会令 `odom_valid` 保持为假。MAVROS 2.17.0 的同一处使用世界系 `frame_id`。遇到上述情况时，选用含此修复且适配板上 ROS 发行版的 MAVROS，重新核对话题头和手搬方向。 [2.16.0 源码](https://github.com/mavlink/mavros/blob/2.16.0/mavros/src/plugins/local_position.cpp#L184-L191) · [2.17.0 源码](https://github.com/mavlink/mavros/blob/2.17.0/mavros/src/plugins/local_position.cpp#L184-L191)

```bash
ros2 pkg xml mavros --tag version
ros2 topic echo /mavros/local_position/pose --field header --once --qos-reliability best_effort
ros2 topic echo /mavros/local_position/velocity_local --field header --once --qos-reliability best_effort
```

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

## 6. 从仿真结果到真机验收

两端运行同一份 `prometheus_pid/position_controller`。它读取位置、速度和姿态，根据任务计算目标姿态与归一化推力。把它迁到 Jetson 后，变化集中在以下接口。

| 核对项 | 工作站 PX4 SIH | Jetson 与真实飞控 |
| --- | --- | --- |
| 控制反馈与位置参照 | 控制器使用 PX4 的状态估计。演示另取物理模型真值 `sim_truth`，按各自的起飞位置检查相对位移。 | 控制器使用 MAVROS 的飞控估计。动捕同时是飞控的融合输入，因此核对比例、轴向与外参时，需以独立量取的位移和已知朝向作参照。 |
| 坐标与推力 | `sitl_bridge` 在 ROS 的 ENU/FLU 和 PX4 的 NED/FRD 间转换。可选的推力辨识使用桥接发出的推力和仿真 IMU 比力。 | `vision_adapter` 将刚体位姿标定为米制 ENU/FLU，MAVROS 负责转换到飞控坐标。当前真机桥使用固定推力模型，悬停油门应取该机实测值。 |
| 任务与控制权 | 演示脚本发出起飞、航点和降落任务，SIH 桥向模拟飞控请求切换模式、解锁及降落。 | 飞手负责模式、解锁和起降。`CURRENT_POS_HOVER` 用于交接当前位置目标。`LAND` 撤销外部输出，实际降落模式由飞手选择。 |

| 验收层级 | 可观察的通过条件 | 现有覆盖 |
| --- | --- | --- |
| 控制器与适配器单元测试 | 组合外参后，位置和朝向符合已知算例。对角线指令满足总倾角限制。错误任务编号及超时轨迹产生的姿态被适配器丢弃。 | 已有工作站测试记录。 |
| 合成数据经过 ROS 2 节点 | 已知原始位移换算为预期米数，姿态目标带当前任务编号。停止位姿源后 `odom_valid` 变为假，恢复数据后须有新任务才重新产生姿态目标。监看期间适配器未创建 MAVROS 姿态设定点发布器。 | 已在工作站的监看配置验证。 |
| 实际 MAVROS 与模拟飞控通信 | 飞控保持上锁，心跳、位置、速度与估计状态持续更新，位置和速度消息头均为 `map`。 | 工作站用 MAVROS 2.17.0 通过回环 UDP 连接 PX4 SIH。20 秒内收到 19 帧心跳、583 帧位置、582 帧速度和 19 帧估计状态。两个坐标系均为 `map`，始终 `armed=false`。此轮使用模拟飞控自身的定位。 |
| SIH 闭环演示 | 悬停、航点均须在估计与真值两套容差内持续 1 秒，结束时同时观察到落地和上锁。 | 合并后首轮航点保持超时，复测完成全程。[仿真记录](SIMULATION.md#运行测试任务) |
| Jetson 拆桨台架 | 已知手搬位移及偏航与标定位姿、PX4 估计方向和量级相符，飞控日志显示所选外部观测参与融合。监看时捕获当前位置后，手搬偏离目标能看到对应的恢复指令。遮挡后旧任务不再产生姿态目标。 | 待该 Jetson、飞控和标记体组合实测。记录已知位移、读数和时间戳。 |
| 本机型飞行 | 飞行记录中能对应飞手交接、悬停和接回控制的时刻。以试验前约定的距离和持续时间判读悬停误差，并核对接回后飞行模式与外部输出状态。 | 待该机台架验收后实测。保存 rosbag 和同一架次的 PX4 ULog。 |

第 1 节的 `colcon test` 命令同时运行单元和跨节点测试。跨节点用例启动实际的两个 Python 适配器和 C++ 位置控制器，向 ROS 话题注入合成动捕、心跳与估计状态。它检查输入 1250 按毫米配置换算成 1.25 m，断流后旧目标停止更新，恢复后要等新的任务编号。MAVROS 插件、飞控 EKF 和动捕遮挡时采集软件的实际表现，需在后续台架分别核对。 [跨节点测试](src/mocap_px4/test/test_hardware_graph.py) · [交接与失联测试](src/mocap_px4/test/test_vehicle.py)

2026-12-13 的工作站验收从干净源码构建了 4 个真机包。逐用例统计为控制器 5 项、动捕适配 7 项、飞控适配 8 项、跨节点 1 项，合计 21 项。含测试程序本身的运行结果，`colcon test-result` 汇总为 25 项，错误、失败、跳过均为 0。
