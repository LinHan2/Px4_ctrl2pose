# ROS 2 Humble 接收青瞳 CMTracker 动捕数据

以下命令从工作空间根目录运行。本机已有目录为 `~/Desktop/UAV/mocap_ctrl`，按 [项目首页](README.md) 克隆后的目录为 `~/Px4_ctrl2pose/mocap_ctrl`。在各终端使用相同的 ROS 域。

此前的现场测试已验证 Ubuntu 通过 Wi-Fi 连接 `192.168.31.47:3883`，可以订阅到 `body5` 的位姿，短时实测约 100 Hz。CMTracker 通过 `MCServer` 发送刚体数据，`body5` 对应刚体 ID 5。这里的 `vrpn_mocap` 源码来自“北航-杭州研究院动捕资料”中的青瞳 ROS 2 插件。

## 1. 启动 ROS 2 桥接

在 CMTracker 的「接口 → VRPN 设置」中启用 VRPN 输出，并让相机跟踪到 `body5`。在 Ubuntu 的终端 1 进入工作空间并加载 Humble。

```bash
cd ~/Desktop/UAV/mocap_ctrl
source /opt/ros/humble/setup.bash
```

首次使用或清理过 `install/` 时，在同一终端构建接收包。它通过 `ros-humble-vrpn` 连接 VRPN 服务。

```bash
rosdep install --from-paths src/vrpn_mocap --ignore-src -y
colcon build --packages-select vrpn_mocap
```

加载已构建的包并启动桥接。将示例地址替换为现场服务端的地址。

```bash
source install/local_setup.bash
ros2 launch ./mocap.launch.yaml server:=192.168.31.47 port:=3883
```

启动配置开启了 `multi_sensor`，因此每个刚体都有带自己 ID 后缀的话题。日志中出现 `Created new tracker MCServer` 和 `Creating sensor 5` 后，即可查看 ID 5 对应的话题。

## 2. 查看和订阅 body5

保持终端 1 运行，在终端 2 执行以下命令。去掉 `--once` 可连续查看，按 `Ctrl+C` 停止。

```bash
source /opt/ros/humble/setup.bash
ros2 topic list -t
ros2 topic echo /vrpn_mocap/MCServer/pose_id_5 --qos-reliability best_effort --once
ros2 topic hz /vrpn_mocap/MCServer/pose_id_5
```

| 话题 | 消息类型 |
| --- | --- |
| `/vrpn_mocap/MCServer/pose_id_5` | `geometry_msgs/msg/PoseStamped` |
| `/vrpn_mocap/MCServer/velocity_id_5` | `geometry_msgs/msg/TwistStamped` |
| `/vrpn_mocap/MCServer/accel_id_5` | `geometry_msgs/msg/AccelStamped` |

`PoseStamped` 中的 `pose.position` 是位置，`pose.orientation` 是按 `x, y, z, w` 排列的四元数。桥接沿用 CMTracker 的坐标轴和位置数值，消息的 `header.frame_id` 为 `world`。实测位置约为 `(1442, 2052, 44.8)`，数值量级像毫米。以 CMTracker「VRPN 设置」中的单位为准，确认是毫米后，用于以米为单位的计算时将位置除以 1000。

如果用 Python 节点订阅，使用 `qos_profile_sensor_data` 匹配发布端的 Best Effort QoS。下面的 `node` 和 `on_pose` 分别是已有的 ROS 2 节点和位姿回调。

```python
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data

subscription = node.create_subscription(
    PoseStamped,
    "/vrpn_mocap/MCServer/pose_id_5",
    on_pose,
    qos_profile_sensor_data,
)
```

## 3. 用 RViz2 查看 body5

保持 VRPN 桥接运行，在 `mocap_ctrl` 目录下打开保存好的 RViz 配置。

```bash
source /opt/ros/humble/setup.bash
rviz2 -d ./body5.rviz
```

红、绿、蓝三条轴分别表示 `body5` 的 X、Y、Z 方向。配置以 `world` 为固定坐标系，直接显示动捕发送的位置数值，视角初始对准现场观测到的起始位置。可用滚轮缩放，按住鼠标中键平移。如果原始值是毫米，原始视图中 1000 个坐标单位对应实际 1 米。真机工作流用标定后的米制话题 `/uav1/prometheus/vision_pose`，在工作空间运行 `rviz2 -d ./flight.rviz` 查看。标定和启动步骤见 [项目首页](README.md)。

## 4. 排查收不到数据

- 启动后迟迟没有发现 `MCServer` 时，核对服务端局域网 IP、端口及 CMTracker 的 VRPN 开关。
- 发现 `MCServer` 后没有 `pose_id_5` 时，确认 CMTracker 里刚体 ID 是 5、刚体正在被相机跟踪，并用 `ros2 topic list -t` 查看当前出现的 ID。
- 能看到话题但订阅端没有消息时，核对两个终端的 `ROS_DOMAIN_ID` 和订阅端 QoS。可用 `ros2 topic info -v /vrpn_mocap/MCServer/pose_id_5` 查看发布端设置。
