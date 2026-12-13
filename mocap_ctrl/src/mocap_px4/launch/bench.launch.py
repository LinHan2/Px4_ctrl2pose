from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = LaunchConfiguration('config')
    share = Path(get_package_share_directory('mocap_px4'))
    return LaunchDescription([
        DeclareLaunchArgument('server', description='CMTracker VRPN server IP or hostname'),
        DeclareLaunchArgument('port', default_value='3883'),
        DeclareLaunchArgument('config', default_value=str(share / 'config' / 'hardware.yaml')),
        Node(package='vrpn_mocap', executable='client_node', namespace='vrpn_mocap',
             name='vrpn_mocap_client_node', output='screen', parameters=[{
                 'server': ParameterValue(LaunchConfiguration('server'), value_type=str),
                 'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                 'multi_sensor': True, 'sensor_data_qos': True}]),
        Node(package='mocap_px4', executable='vision_adapter', namespace='uav1',
             output='screen', parameters=[config]),
        Node(package='mocap_px4', executable='vehicle_adapter', namespace='uav1',
             output='screen', parameters=[config]),
        Node(package='prometheus_pid', executable='position_controller', namespace='uav1',
             output='screen', parameters=[config],
             # 外部指令先经 vehicle_adapter 校验，位置控制器只订阅其转发的指令。
             remappings=[('prometheus/command', 'prometheus/controller_command')]),
    ])
