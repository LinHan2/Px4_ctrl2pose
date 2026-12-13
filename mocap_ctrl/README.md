# 动捕定位与 PX4 位置控制

本目录是独立的 ROS 2 工作空间，面向使用 CMTracker、Jetson 和 PX4 的单台四旋翼。它包含动捕接收、坐标标定、PX4 状态与指令适配、位置外环和台架启动配置。PX4 在飞控上运行，Jetson 通过 MAVROS 与飞控通信。

本机工作空间在 `~/Desktop/UAV/mocap_ctrl`。按下方命令克隆 GitHub 仓库后，工作空间在 `~/Px4_ctrl2pose/mocap_ctrl`。两种路径下都从含有 `src/` 的这一层运行命令。

- 订阅 body5、核对原始数据单位和在 RViz2 中查看刚体，见 [动捕接收说明](MOCAP.md)。
- 在工作站运行位置外环、PX4 SITL 和 RViz2，见 [本机仿真说明](SIMULATION.md)。
- 在 Jetson 上接线、配置 MAVROS 和验收 PX4 外部定位融合，见 [Jetson 联调说明](JETSON.md)。本页给出构建、台架启动与实机交接步骤。
- GitHub 尚未同步或实验室只能通过有线网传文件时，可从[工作站导出 Git bundle](JETSON.md#把已提交的源码送到-jetson)，在 Jetson 取得相同提交。

| 路径 | 用途 |
| --- | --- |
| `src/vrpn_mocap`、`mocap.launch.yaml`、`body5.rviz` | 读取和显示 CMTracker 原始刚体数据 |
| `src/mocap_px4/scripts/vision_adapter` | 按实测单位、坐标系和刚体安装外参转换位姿，转发给 MAVROS |
| `src/mocap_px4/scripts/vehicle_adapter` | 组合飞控状态和世界系速度，管理从监看到实际输出的人工交接 |
| `src/prometheus_pid`、`src/prometheus_msgs` | 位置控制律和任务消息。姿态输出携带输入任务的 command_id |
| `src/mocap_px4/config/hardware.yaml`、`flight.rviz` | 机体标定、控制参数，以及米制动捕位姿与 PID 目标的显示 |
| `src/prometheus_sim`、`sim.launch.py`、`launch_px4_sitl.sh`、`sim.rviz` | 本机仿真的 SIH 桥接、PX4 启动和 RViz2 配置 |

## 在 Jetson 上构建

以下命令适用于已配置 ROS 2 Humble 的 Ubuntu 22.04 ARM64。首次使用需要 Git、colcon、rosdep 和可访问的 ROS 软件源。新终端先加载 Humble，然后加载本目录的 install/local_setup.bash。命令在同一个终端顺序执行。

```bash
cd ~
git clone https://github.com/LinHan2/Px4_ctrl2pose.git
cd Px4_ctrl2pose/mocap_ctrl
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/mocap_px4 src/prometheus_msgs src/prometheus_pid src/vrpn_mocap --ignore-src --rosdistro humble -y
colcon build --symlink-install --packages-up-to mocap_px4
source install/local_setup.bash
colcon test --packages-select prometheus_pid mocap_px4 --return-code-on-test-failure
colcon test-result --verbose
```

工作站和 Jetson 跨主机查看话题时，两端使用相同 ROS 域并启用局域网发现。真机实验使用独立于仿真的域。MAVROS 的位置插件需要 GeographicLib 的地球重力场数据；按已安装 MAVROS 版本的说明准备数据集。 [MAVROS 安装说明](https://github.com/mavlink/mavros/blob/ros2/mavros/README.md)

## 拆桨核对动捕与飞控

1. 在 CMTracker 开启 VRPN，把 ID 5 的标记刚体固定到飞机上。先单独启动原始接收，服务器地址取现场值。另一个终端在本目录执行 `rviz2 -d ./body5.rviz` 可看原始数据。

   ```bash
   ros2 launch ./mocap.launch.yaml server:=192.168.31.47 port:=3883
   # 在另一个已加载工作空间的终端执行
   ros2 topic echo /vrpn_mocap/MCServer/pose_id_5 --qos-reliability best_effort --once
   ```

2. 手搬已知距离，例如沿单轴移动 0.50 m。原始值变化 500 时，`position_scale` 填 0.001。复制配置后填写实验场 ENU 和机体 FLU 的外参。计算顺序是 `T_world_body = T_world_mocap × T_mocap_marker × T_marker_body`；两组平移量均以米为单位，四元数顺序为 x、y、z、w。核对抬高、前移、转向及遮挡行为后，在本机配置中将 `calibration_confirmed` 设为 true。接收器以本机收到 VRPN 数据的时刻打戳；若遮挡时厂商仍重发旧值，需要先在采集端解决有效性判别。

   ```bash
   mkdir -p ~/.config/mocap_ctrl
   cp -n src/mocap_px4/config/hardware.yaml ~/.config/mocap_ctrl/hardware.yaml
   ```

3. 关闭上一步的单独接收进程。通过 USB 或已核对接线和波特率的 TELEM 口连接 PX4。在 Jetson 确认设备和权限，根据实际端口设置 FCU_URL，再启动 MAVROS。单独在另一个终端启动本项目。bench.launch.py 自带 VRPN 接收器。

   ```bash
   ls -l /dev/serial/by-id/
   ros2 launch mavros px4.launch --show-args
   # FCU_URL 填本机确认的设备及波特率，例如 /dev/ttyACM0:57600
   ros2 launch mavros px4.launch fcu_url:="${FCU_URL:?请先设置实际飞控串口}"
   ```

   ```bash
   ros2 launch mocap_px4 bench.launch.py server:=192.168.31.47 config:="$HOME/.config/mocap_ctrl/hardware.yaml"
   ```

4. 检查 `/mavros/state` 的 connected、armed，检查 `/mavros/estimator_status`、`/mavros/local_position/pose` 和 `/mavros/local_position/velocity_local` 是否持续更新。适配器向 `/mavros/vision_pose/pose` 发布标定后的米制位姿。按飞控固件版本配置外部视觉融合，在飞控查看 `vehicle_visual_odometry` 及 EKF 的外部位置融合标志。用已知距离和偏航同时对照飞控估计与动捕。`odom_valid` 取决于动捕新鲜度与飞控估计状态，需单独从飞控确认它确实融合了外部定位。 [PX4 外部位姿融合](https://docs.px4.io/v1.16/en/ros/external_position_estimation)

5. 默认配置下，控制器产生的姿态仅供 ROS 侧查看。状态有效时捕获当前位置作为悬停参考，在另一个终端查看 `/uav1/prometheus/attitude_target`。改变被手持机体的位置和航向，观察恢复方向、推力和 command_id。用 `rviz2 -d ./flight.rviz` 比较标定后的位姿与悬停目标。

   ```bash
   ros2 topic echo --once /uav1/prometheus/state
   ros2 topic pub --once /uav1/prometheus/command prometheus_msgs/msg/UAVCommand \
     "{header: {stamp: now, frame_id: world}, command_id: $(date +%s), agent_cmd: 2}"
   ros2 topic echo --once /uav1/prometheus/attitude_target
   ```

任务必须使用当前时间戳、world 坐标系和递增的非零编号。上例按秒生成编号，两次发送至少间隔一秒。验证遮挡、中断、断开 MAVROS 后 odom_valid 变为 false，恢复后需要新任务才会产生新的控制输出。

## 实机交接

先用这架飞机实测的质量、悬停油门、控制增益与倾角限制替换台架示例值，并验收 PX4 自身定点、遥控接管和 Offboard 失联保护。实机桥接目前使用固定推力模型；其输入没有实现在线辨识所需的真机油门回传与同步 IMU。 [PX4 Offboard](https://docs.px4.io/v1.16/en/flight_modes/offboard) · [PX4 失效保护](https://docs.px4.io/v1.16/en/config/safety)

- 在不同方向和航向手搬飞机，核实 MAVROS 的 map 与标定 world 具有相同原点、轴向及航向。确认后可在机体专用配置中设置 `world_alignment_confirmed: true`。实际送姿态还需设置 `allow_output: true` 并重启节点。
- 飞手负责模式、起降与解锁。设计的首次交接从已验证的 PX4 POSCTL 悬停开始。适配器提供 `/uav1/vehicle_adapter/enable_output`（std_srvs/srv/SetBool）。从授权开始计时，发送新的 CURRENT_POS_HOVER、建立设定点流和飞手切换 OFFBOARD 都应在同一 10 秒窗口内完成。此后接受定点或带位置、速度、加速度的轨迹参考。轨迹参考超过 0.30 秒未更新即撤销输出。
- 撤销服务、离开 OFFBOARD、状态/姿态输出超时或 LAND 指令都会停止外部输出。LAND 在本接口中用于释放外部控制；实际降落需由飞手选择 PX4 降落模式。恢复时重新授权并发送新任务。

现有验证覆盖本机 Humble 构建、控制律/适配器单元测试及合成数据经过真实 ROS 2 节点的监看流程。Jetson 实机的定位融合、输出方向和空中交接需要逐机验收。
