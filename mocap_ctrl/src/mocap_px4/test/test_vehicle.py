"""Exercise the handover with in-memory messages; no MAVROS publisher is created."""
from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path
from time import monotonic

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import EstimatorStatus, State
from prometheus_msgs.msg import AttitudeTarget, UAVCommand
from std_srvs.srv import SetBool

script = Path(__file__).resolve().parents[1] / 'scripts' / 'vehicle_adapter'
loader = SourceFileLoader('vehicle_adapter', str(script))
vehicle = module_from_spec(spec_from_loader(loader.name, loader))
loader.exec_module(vehicle)


class Recorder:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '149')
    rclpy.init(args=[])
    adapter = vehicle.VehicleAdapter()
    adapter.command_pub = Recorder()
    try:
        yield adapter
    finally:
        adapter.destroy_node()
        rclpy.shutdown()


def update_inputs(node, mode='POSCTL'):
    stamp = node.get_clock().now().to_msg()
    pose, vision, velocity = PoseStamped(), PoseStamped(), TwistStamped()
    pose.pose.orientation.w = vision.pose.orientation.w = 1.0
    pose.header.frame_id = velocity.header.frame_id = 'map'
    vision.header.frame_id = 'world'
    velocity.twist.linear.y = 0.5
    estimator = EstimatorStatus(attitude_status_flag=True, velocity_horiz_status_flag=True,
                                velocity_vert_status_flag=True, pos_vert_abs_status_flag=True,
                                pos_horiz_rel_status_flag=True)
    heartbeat = State(armed=True, mode=mode, connected=True)
    for key, msg in [('pose', pose), ('velocity', velocity), ('vision', vision),
                     ('estimator', estimator), ('heartbeat', heartbeat)]:
        msg.header.stamp = stamp
        node.receive(key, msg)


def enable(node):
    return node.enable(SetBool.Request(data=True), SetBool.Response()).success


def command(node, command_id, kind=UAVCommand.CURRENT_POS_HOVER, mode=UAVCommand.XYZ_POS, stamp=None):
    cmd = UAVCommand(command_id=command_id, agent_cmd=kind, move_mode=mode)
    cmd.header.frame_id = 'world'
    cmd.header.stamp = node.get_clock().now().to_msg() if stamp is None else stamp
    node.command(cmd)


def output(node, command_id, throttle=0.45):
    msg = AttitudeTarget(command_id=command_id, yaw=0.5, throttle=throttle)
    msg.header.frame_id = 'world'
    msg.header.stamp = node.get_clock().now().to_msg()
    node.attitude(msg)


def start_session(node):
    update_inputs(node)
    node.allow_output = node.aligned = True
    node.setpoint_pub = Recorder()
    assert enable(node)
    command(node, 1)
    output(node, 1)
    update_inputs(node, mode='OFFBOARD')
    assert node.in_offboard


def test_monitor_and_estimate_validity(node):
    update_inputs(node)
    state = node.make_state()
    assert state.odom_valid and state.connected
    assert list(state.velocity) == [0.0, 0.5, 0.0]
    assert node.setpoint_pub is None and not enable(node)
    command(node, 10)
    assert node.command_pub.messages[-1].command_id == 10
    node.inputs['vision'].header.stamp.sec -= 3
    assert not node.make_state().odom_valid
    update_inputs(node)
    node.inputs['velocity'].header.frame_id = 'base_link'
    assert not node.make_state().odom_valid
    update_inputs(node)
    node.inputs['estimator'].const_pos_mode_status_flag = True
    assert not node.make_state().odom_valid


def test_operator_handover_and_command_identity(node):
    update_inputs(node)
    node.setpoint_pub = Recorder()
    node.allow_output = True
    assert not enable(node)
    node.aligned = True
    assert enable(node)
    command(node, 1, UAVCommand.MOVE)
    output(node, 1)
    assert not node.setpoint_pub.messages
    command(node, 2)
    output(node, 1)
    assert not node.setpoint_pub.messages
    output(node, 2)
    target = node.setpoint_pub.messages[-1]
    assert target.type_mask == 7
    assert target.thrust == pytest.approx(0.45)
    assert vehicle.angles(target.orientation) == pytest.approx([0.0, 0.0, 0.5])
    update_inputs(node, mode='OFFBOARD')
    update_inputs(node, mode='POSCTL')
    output(node, 2)
    assert node.enabled_at is None and len(node.setpoint_pub.messages) == 1
    assert enable(node)
    output(node, 2)
    assert len(node.setpoint_pub.messages) == 1


def test_lost_trajectory_stream_requires_new_authorization(node):
    start_session(node)
    command(node, 5, UAVCommand.MOVE, UAVCommand.TRAJECTORY)
    output(node, 5)
    assert node.trajectory_deadline is not None
    node.trajectory_deadline = monotonic() - 0.001
    output(node, 5)
    assert node.enabled_at is None
    assert len(node.setpoint_pub.messages) == 2
    command(node, 6, UAVCommand.MOVE, UAVCommand.TRAJECTORY)
    output(node, 6)
    assert len(node.setpoint_pub.messages) == 2


def test_estimate_loss_and_land_revoke_output(node):
    start_session(node)
    node.inputs['vision'].header.stamp.sec -= 3
    node.tick()
    update_inputs(node)
    assert node.enabled_at is None
    assert enable(node)
    command(node, 5)
    output(node, 5)
    command(node, 6, UAVCommand.LAND)
    assert node.command_pub.messages[-1].agent_cmd == UAVCommand.LAND
    output(node, 5)
    assert node.enabled_at is None and len(node.setpoint_pub.messages) == 2


def test_stale_and_out_of_order_commands_are_not_forwarded(node):
    update_inputs(node)
    command(node, 10)
    stale = node.get_clock().now().to_msg()
    stale.sec -= 1
    command(node, 11, stamp=stale)
    command(node, 10)
    command(node, 9)
    assert [msg.command_id for msg in node.command_pub.messages] == [10]
    command(node, 11)
    assert [msg.command_id for msg in node.command_pub.messages] == [10, 11]


def test_posctl_handover_expires_even_with_fresh_output(node, monkeypatch):
    now = 100.0
    monkeypatch.setattr(vehicle, 'monotonic', lambda: now)
    update_inputs(node)
    node.allow_output = node.aligned = True
    node.setpoint_pub = Recorder()
    assert enable(node)
    command(node, 1)
    now = 109.9
    output(node, 1)
    assert len(node.setpoint_pub.messages) == 1
    now = 110.0
    output(node, 1)
    assert node.enabled_at is None and len(node.setpoint_pub.messages) == 1


def test_fcu_disconnect_and_reconnect_require_new_authorization(node):
    start_session(node)
    heartbeat = State(connected=False, armed=True, mode='OFFBOARD')
    heartbeat.header.stamp = node.get_clock().now().to_msg()
    node.receive('heartbeat', heartbeat)
    assert not node.make_state().connected and node.enabled_at is None
    update_inputs(node)
    assert node.make_state().odom_valid
    output(node, 1)
    assert len(node.setpoint_pub.messages) == 1
    assert enable(node)
    command(node, 2)
    output(node, 2)
    assert len(node.setpoint_pub.messages) == 2


def test_throttle_out_of_range_revokes_session(node):
    start_session(node)
    output(node, 1, throttle=1.1)
    assert node.enabled_at is None
    output(node, 1)
    assert len(node.setpoint_pub.messages) == 1
