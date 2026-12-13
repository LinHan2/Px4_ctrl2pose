"""Exercise the three bench nodes through DDS with synthetic VRPN/MAVROS messages."""
from contextlib import contextmanager
import os
from pathlib import Path
import subprocess
from time import monotonic

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import EstimatorStatus, State
from prometheus_msgs.msg import AttitudeTarget, UAVCommand, UAVState
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


@contextmanager
def running_node(package, executable, namespace, *arguments):
    binary = Path(get_package_prefix(package)) / 'lib' / package / executable
    process = subprocess.Popen([str(binary), '--ros-args', '-r', '__ns:=' + namespace, *arguments])
    try:
        yield
        assert process.poll() is None, f'{executable} exited with code {process.returncode}'
    finally:
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


class BenchProbe(Node):
    def __init__(self, namespace):
        super().__init__('bench_probe', namespace=namespace)
        self.stream_vision = True
        self.states = []
        self.vision = []
        self.attitudes = []
        self.create_subscription(UAVState, 'prometheus/state', self.states.append, 10)
        self.create_subscription(PoseStamped, 'mavros/vision_pose/pose', self.vision.append, 10)
        self.create_subscription(AttitudeTarget, 'prometheus/attitude_target', self.attitudes.append, 10)
        self.command = self.create_publisher(UAVCommand, 'prometheus/command', 10)
        self.raw = self.create_publisher(PoseStamped, 'body5', qos_profile_sensor_data)
        self.inputs = []
        pose = PoseStamped()
        pose.pose.position.x = 1.25
        pose.pose.orientation.w = 1.0
        pose.header.frame_id = 'map'
        velocity = TwistStamped()
        velocity.header.frame_id = 'map'
        estimator = EstimatorStatus(attitude_status_flag=True, velocity_horiz_status_flag=True,
                                    velocity_vert_status_flag=True, pos_vert_abs_status_flag=True,
                                    pos_horiz_rel_status_flag=True)
        for topic, msg in [('state', State(connected=True, mode='POSCTL')),
                           ('estimator_status', estimator), ('local_position/pose', pose),
                           ('local_position/velocity_local', velocity)]:
            pub = self.create_publisher(type(msg), 'mavros/' + topic, qos_profile_sensor_data)
            self.inputs.append((pub, msg))
        self.create_timer(0.04, self.publish_inputs)

    def publish_inputs(self):
        stamp = self.get_clock().now().to_msg()
        for pub, msg in self.inputs:
            msg.header.stamp = stamp
            pub.publish(msg)
        if self.stream_vision:
            raw = PoseStamped()
            raw.header.stamp = stamp
            raw.header.frame_id = 'world'
            raw.pose.position.x = 1250.0
            raw.pose.orientation.w = 1.0
            self.raw.publish(raw)

    def hover(self, command_id):
        msg = UAVCommand(command_id=command_id, agent_cmd=UAVCommand.CURRENT_POS_HOVER)
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        self.command.publish(msg)

    def spin(self):
        rclpy.spin_once(self, timeout_sec=0.02)
        assert self.count_publishers('mavros/setpoint_raw/attitude') == 0

    def until(self, description, condition):
        deadline = monotonic() + 8
        while not condition():
            assert monotonic() < deadline, 'Timed out waiting for ' + description
            self.spin()

    def observe_for(self, duration):
        deadline = monotonic() + duration
        while monotonic() < deadline:
            self.spin()


def test_calibration_dropout_and_new_command(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '76')
    namespace = f'/mocap_test_{os.getpid()}'
    mavros = ['-p', 'mavros_ns:=' + namespace + '/mavros']
    vision_args = [*mavros, '-p', 'raw_pose_topic:=' + namespace + '/body5']
    command_remap = ['-r', 'prometheus/command:=prometheus/controller_command']
    rclpy.init(args=[])
    probe = BenchProbe(namespace)
    try:
        with running_node('mocap_px4', 'vehicle_adapter', namespace, *mavros), \
                running_node('prometheus_pid', 'position_controller', namespace, *command_remap):
            # 默认标定开关关闭。确认原始位姿已有订阅，再观察输出，避免把 DDS 发现延迟误当成拦截。
            with running_node('mocap_px4', 'vision_adapter', namespace, *vision_args):
                probe.until('sensor subscribers and PX4 heartbeat',
                            lambda: probe.raw.get_subscription_count() and probe.states
                            and probe.states[-1].connected)
                probe.observe_for(0.3)
                assert not probe.vision and not probe.states[-1].odom_valid

            with running_node('mocap_px4', 'vision_adapter', namespace, *vision_args,
                              '-p', 'calibration_confirmed:=true', '-p', 'position_scale:=0.001',
                              '-p', 'world_from_mocap_xyz_m:=[0.0, 0.5, 0.0]'):
                probe.until('calibrated vision and valid controller state',
                            lambda: probe.vision and probe.states[-1].odom_valid
                            and probe.command.get_subscription_count()
                            and probe.count_subscribers('prometheus/controller_command'))
                calibrated = probe.vision[-1]
                assert calibrated.header.frame_id == 'world'
                assert (calibrated.pose.position.x, calibrated.pose.position.y) == pytest.approx((1.25, 0.5))
                probe.observe_for(0.25)
                assert not probe.attitudes
                probe.hover(101)
                probe.until('PID response to command 101',
                            lambda: probe.attitudes and probe.attitudes[-1].command_id == 101)
                assert probe.attitudes[-1].throttle == pytest.approx(0.5)

                # 仅中断原始动捕。合成飞控位姿、速度、心跳与估计状态继续刷新。
                probe.stream_vision = False
                probe.until('odometry invalidation', lambda: not probe.states[-1].odom_valid)
                assert probe.states[-1].connected
                probe.observe_for(0.2)  # 排空失效前在途的姿态消息。
                before_loss = len(probe.attitudes)
                probe.observe_for(0.3)
                assert len(probe.attitudes) == before_loss

                probe.stream_vision = True
                probe.until('valid odometry after recovery', lambda: probe.states[-1].odom_valid)
                probe.observe_for(0.3)
                assert len(probe.attitudes) == before_loss
                probe.hover(102)
                probe.until('PID response to command 102', lambda: probe.attitudes[-1].command_id == 102)
    finally:
        probe.destroy_node()
        rclpy.shutdown()
