# Prometheus 位置 PID 和 PX4 本机仿真

这个工作空间用 ROS 2 Humble 运行 AMOVLAB Prometheus 的位置外环 PID，用 PX4 SITL 的 Quad X SIH 模型运行飞控与物理仿真，在 RViz2 显示实际位置、姿态和轨迹。模型与悬停推力参数用于本机仿真。首次评估自己的飞机时，应按实际机架、质量、推力和飞控配置重新验收。

仿真通过 Prometheus 的命令与状态接口连接位置外环，将姿态和推力交给 PX4。位置外环保留 PID 和加速度前馈，根据期望合力和航向生成姿态。仿真的 8° 限制作用于总倾角，沿对角线移动时同样生效。ROS 1 消息的字段改为 ROS 2 小写命名，枚举值和常用接口语义沿用上游。 [PID 来源和移植说明](src/prometheus_pid/UPSTREAM.md)

## 启动本机仿真

在本机进入 `~/Desktop/UAV/mocap_ctrl`。按 [项目首页](README.md) 克隆仓库时，在相应终端使用 `~/Px4_ctrl2pose/mocap_ctrl`。本仿真使用 ROS 2 Humble、RViz2、NumPy、SciPy、C/C++ 编译器及带 SIH 模型的 PX4 SITL 构建。

启动脚本默认读取工作空间同级的 `../PX4-Autopilot/build/px4_sitl_default`。本机已有的 PX4 构建位于 `~/Desktop/UAV/PX4-Autopilot/build/px4_sitl_default`。在其他位置克隆本仓库时，在启动终端将 `PX4_SITL_BUILD` 设为已有 SITL 构建的绝对路径，例如 `export PX4_SITL_BUILD="$HOME/Desktop/UAV/PX4-Autopilot/build/px4_sitl_default"`。目录内应有 `bin/px4` 和 `etc/init.d-posix/rcS`。

在终端 1 首次构建依赖和仿真包。

```bash
cd ~/Desktop/UAV/mocap_ctrl
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/prometheus_msgs src/prometheus_pid src/prometheus_sim --ignore-src -y
python3 -m pip install --target build/sim_python 'pymavlink==2.4.49'
colcon build --packages-up-to prometheus_pid prometheus_sim
```

在同一目录启动仿真。复用已经构建的工作空间时可直接从以下命令开始。

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch ./sim.launch.py
```

仿真启动时 PX4 保持未解锁。ROS 域为 `59`，DDS 发现与 PX4 MAVLink 监听限于本机。加 `rviz:=false` 可在无桌面环境运行。按 `Ctrl+C` 退出。

## 选择推力模型

SIH 启动默认使用固定的悬停油门 `hover_throttle:=0.49`。这是根据该模型在近水平飞行时辨识出的推力系数约 20 m/s² 换算得到的值。要试验从 px4ctrl 借鉴的在线推力估计，可用下面的命令启动同一个仿真。在第二个终端照常运行演示，两次试验之间先退出上一个 launch。

```bash
ros2 launch ./sim.launch.py adaptive_thrust:=true
```

模型为 `f_z ≈ k × u`。`f_z` 是 FLU 机体 Z 轴加速度计比力（m/s²），水平静止时约为 +9.8。`u` 是桥实际发往 PX4 的归一化总推力，范围为 0 到 1。初值为 `k = g / hover_throttle`。桥为 IMU 和发送事件使用同一 ROS 时钟打戳，默认把 IMU 与约 40 毫秒前的推力配对。参数 `thrust_delay_s` 描述推力指令到比力测量之间的延迟，动捕定位另有自己的延迟。

每次用递推最小二乘更新一个系数。重复或失序的样本、已用过的推力指令、油门触及控制限幅、预测误差超过 0.4g 的样本都会被过滤。系数限制在初值的 0.5 到 2 倍之间，重启节点时重新从配置的悬停油门初始化。

只有收到有效飞行状态和离地报告、正在 OFFBOARD 执行位置任务且实际总倾角在 15° 以内，估计器才接纳符合条件的样本。其余时间沿用上一个系数。开启估计后，可在域 59 的终端查看每次被接纳后得到的系数。

```bash
ros2 topic echo /uav1/prometheus/thrust_to_acceleration --qos-reliability best_effort
```

## 运行测试任务

在终端 2 运行以下命令。任务先起飞到离起始位置上方约 0.8 米，悬停后沿东、北分别移动 0.6 米、0.4 米，最后降落并等待 PX4 上锁。演示脚本用飞控估计和仿真物理真值分别检查位置，飞抵目标的容差分别为 0.15 米和 0.20 米。

```bash
cd ~/Desktop/UAV/mocap_ctrl
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=59 ROS_LOCALHOST_ONLY=1
ros2 run prometheus_sim demo
```

RViz 里的青色线表示 PX4 估计轨迹，三轴表示当前姿态，橙色箭头表示 PID 目标。可用 `ros2 topic echo /uav1/prometheus/state --once` 检查模式、上锁状态和米制位置。

2026-12-13 合并工作空间后，默认参数下的首次飞行在航点保持阶段超时。重新启动 SIH，在 PX4 报告就绪后多等待 10 秒再运行同一任务，完成了起飞、悬停、航点、降落和上锁。航点指令编号也出现在 `/uav1/prometheus/attitude_applied` 中。两次运行的结果还不足以确定超时原因。

### 本次控制器迁移验证

2026-12-10 用本机 SIH 分别验证了两种推力配置。两轮都起飞 0.8 米，随后沿东、北方向分别移动 0.6、0.4 米，再由 PX4 自动降落并上锁。表中误差来自 SIH 物理真值，包含三个方向。RMS 表示降落指令前最后一秒的航点距离均方根。

| 推力模型 | 初始悬停油门 | 航点误差 RMS | 发出降落指令时的航点误差 | 任务验收 |
| --- | --- | --- | --- | --- |
| 固定系数 | 0.49 | 9.6 cm | 16.1 cm | 通过 |
| 在线估计 | 0.48 | 7.8 cm | 12.2 cm | 通过 |

在线估计轮共接纳 856 对样本，系数从配置初值 20.42 更新到 19.99 m/s²，对应悬停油门约 0.490。固定系数首轮沿用旧值 0.50，落点三维偏差 0.409 米，超出 0.40 米门槛。按实测系数把 SIH 启动默认值校到 0.49 后复测通过，验收门槛沿用原值。固定模型复测上锁后，PX4 记录了一次垂直速度不稳定的预检告警。两行数据各来自一次单机任务，高速双机跟踪以及自制机的悬停油门仍需单独验证。 原始记录保存在实验工作站的 `mocap_ctrl/log/control-fixed-metrics.log` 和 `mocap_ctrl/log/control-adaptive-metrics.log`。这些本地生成的日志不随 Git 克隆分发。

迁移前的外环曾在同一个 PX4 SITL 实例内连续完成两轮演示。第二轮降落并上锁后，PX4 记录了水平速度不稳定的预检告警。如再次解锁被预检拒绝，先查看 PX4 收到的定位与速度状态，或重新启动本机 SITL 并等待准备就绪提示。

| 用途 | ROS 2 话题和消息 |
| --- | --- |
| 位置任务指令 | `/uav1/prometheus/command` · `prometheus_msgs/msg/UAVCommand` |
| 来自 PX4 的状态 | `/uav1/prometheus/state` · `prometheus_msgs/msg/UAVState` |
| PID 的姿态和归一化推力 | `/uav1/prometheus/attitude_target` · `prometheus_msgs/msg/AttitudeTarget` |
| 桥发往 PX4 的设定点及发送时间 | `/uav1/prometheus/attitude_applied` · `prometheus_msgs/msg/AttitudeTarget` |
| PX4 IMU 的机体 FLU 比力与角速度 | `/uav1/prometheus/imu` · `sensor_msgs/msg/Imu` |
| 已接纳样本更新后的推力系数 | `/uav1/prometheus/thrust_to_acceleration` · `std_msgs/msg/Float64` |
| 供 RViz 显示 | `/uav1/prometheus/odom`、`/uav1/prometheus/trajectory`、`/uav1/prometheus/target` |
| 标准化外部位姿输入 | `/uav1/prometheus/vision_pose` · `geometry_msgs/msg/PoseStamped` |

首轮验证范围包括上方悬停、`MOVE + XYZ_POS` 定点和 `LAND`。控制器也接受 `CURRENT_POS_HOVER` 和 `MOVE + TRAJECTORY`。任务端使用递增的 `command_id`。

## 动捕接口与后续 Jetson 迁移

默认 `vision_source:=sih`。本配置在待机 Hold 模式可能显示预检未通过，该模式要求全局位置。在本次重启后的实例中，PX4 报告本地位置有效、全局位置无效。演示使用本地定位的 OFFBOARD 模式，并在进入模式前持续发送姿态设定点。桥接读取约 50 Hz 的独立仿真真值，将米制位置、姿态和仿真器直接提供的速度通过 MAVLink `ODOMETRY` 发给 PX4 的外部视觉里程计入口。仿真默认关闭 GNSS 和气压高度融合。PX4 中检查 `estimator_aid_src_ev_pos` 的 `fused` 和 `estimator_status_flags` 的 `cs_ev_pos`、`cs_ev_hgt`、`cs_ev_vel`、`cs_ev_yaw` 可确认融合。需要通过模拟 GPS 对照时，在启动参数中使用 `vision_source:=disabled`。

要在仿真中试验标准化的外部位姿发布端，可启动 `ros2 launch ./sim.launch.py vision_source:=topic`。这一路只发送 MAVLink `VISION_POSITION_ESTIMATE`，用位置、高度和偏航做融合。输入使用固定坐标系 `world`、位置单位米、世界系 ENU、机体系 FLU，并带有新鲜时间戳。时间戳重复、倒退或过期的帧会被过滤。现场青瞳 `body5` 的原始话题见 [动捕接收说明](MOCAP.md)，进入这个端口前需核实毫米换算、坐标轴、原点与标记刚体外参。

真机使用 `mocap_px4` 中的 MAVROS 适配器。按实际飞控固件、串口和刚体标定完成拆桨验收，并单独验证定位、指令方向和失联保护。 [Jetson 真机联调步骤](JETSON.md)
