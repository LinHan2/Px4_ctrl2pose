import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    workspace = Path(__file__).resolve().parent
    python_path = os.pathsep.join(filter(None, [
        str(workspace / "build/sim_python"), os.environ.get("PYTHONPATH", ""),
    ]))
    px4 = ExecuteProcess(
        cmd=[str(workspace / "launch_px4_sitl.sh")],
        output="screen",
        additional_env={"PX4_SIH_VISION_SOURCE": LaunchConfiguration("vision_source")},
    )
    bridge = Node(
        package="prometheus_sim",
        executable="sitl_bridge",
        namespace="uav1",
        output="screen",
        parameters=[{"vision_source": LaunchConfiguration("vision_source")}],
        additional_env={"PYTHONPATH": python_path},
    )
    pid = Node(
        package="prometheus_pid",
        executable="position_controller",
        namespace="uav1",
        output="screen",
        parameters=[{
            "takeoff_height": 0.8,
            "hover_throttle": ParameterValue(LaunchConfiguration("hover_throttle"), value_type=float),
            "adaptive_thrust": ParameterValue(LaunchConfiguration("adaptive_thrust"), value_type=bool),
            "thrust_delay_s": ParameterValue(LaunchConfiguration("thrust_delay_s"), value_type=float),
            "kp_xy": 0.7,
            "kv_xy": 1.2,
            "ki_xy": 0.02,
            "kp_z": 1.4,
            "kv_z": 1.5,
            "ki_z": 0.10,
            "tilt_angle_max_deg": 8.0,
        }],
    )
    rviz = Node(
        package="rviz2", executable="rviz2",
        arguments=["-d", str(workspace / "sim.rviz")],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("vision_source", default_value="sih"),
        # SIH 模型在悬停附近每单位归一化推力约产生 20 m/s² 的比力，对应悬停油门约 0.49。
        DeclareLaunchArgument("hover_throttle", default_value="0.49"),
        DeclareLaunchArgument("adaptive_thrust", default_value="false"),
        DeclareLaunchArgument("thrust_delay_s", default_value="0.04"),
        # 仿真使用单独的 ROS 域并限制在本机，观察话题的终端也需使用相同的域。
        SetEnvironmentVariable("ROS_DOMAIN_ID", "59"),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        SetEnvironmentVariable("ROS_LOG_DIR", str(workspace / "log/ros")),
        *[
            RegisterEventHandler(OnProcessExit(
                target_action=process,
                on_exit=[EmitEvent(event=Shutdown(reason=f"{label} exited"))],
            ))
            for process, label in [(px4, "PX4 SITL"), (bridge, "MAVLink bridge"), (pid, "PID")]
        ],
        px4,
        bridge,
        pid,
        rviz,
    ])
