"""Exercise the actual ROS node using an isolated domain and a fake CAN bus."""

from collections import deque
from copy import deepcopy
import json
from types import SimpleNamespace

import can
from canbus_cmd_vel import canbus_cmd_vel_node as module
from canbus_cmd_vel.manual_control import COMMAND_ID, encode, NEUTRAL, STATUS_ID
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import pytest
import rclpy


def interface_state():
    """Represent the nested iproute2 JSON observed on Jetson on 16 October."""
    return {'flags': ['NOARP', 'UP', 'LOWER_UP', 'ECHO'],
            'linkinfo': {'info_data': {
                'state': 'ERROR-ACTIVE', 'berr_counter': {'tx': 0, 'rx': 0},
                'bittiming': {'bitrate': 250000}}}}


@pytest.mark.parametrize('nested', [True, False])
def test_interface_accepts_healthy_nested_or_flat_bitrate(monkeypatch, nested):
    state = interface_state()
    info = state['linkinfo']['info_data']
    if not nested:
        info['bittiming_bitrate'] = info.pop('bittiming')['bitrate']
    calls = []

    def read_state(command, **kwargs):
        calls.append(command)
        return json.dumps([state])

    monkeypatch.setattr(module.subprocess, 'check_output', read_state)
    assert module.CanBusCmdVel.check_interface(SimpleNamespace(interface='can0'))
    assert calls == [['ip', '-json', '-details', 'link', 'show', 'can0']]


@pytest.mark.parametrize('rate', [0., 9., 51., float('nan')])
def test_invalid_can_publish_rate_is_rejected_before_opening_can(monkeypatch, rate):
    monkeypatch.setenv('ROS_DOMAIN_ID', '229')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    calls = []
    monkeypatch.setattr(module.can, 'Bus', lambda **kw: calls.append(kw))
    rclpy.init(args=['--ros-args', '-p', 'can_publish_hz:=%s' % rate])
    try:
        with pytest.raises(ValueError):
            module.CanBusCmdVel()
        assert not calls
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('problem', [
    'down', 'wrong_bitrate', 'missing_bitrate', 'stopped', 'error_passive',
    'tx_warning_count', 'rx_warning_count', 'error_warning', 'bus_off',
])
def test_interface_rejects_unready_or_error_states(monkeypatch, problem):
    state = deepcopy(interface_state())
    info = state['linkinfo']['info_data']
    if problem == 'down':
        state['flags'].remove('UP')
    elif problem == 'wrong_bitrate':
        info['bittiming']['bitrate'] = 500000
    elif problem == 'missing_bitrate':
        info.pop('bittiming')
    elif problem in ('stopped', 'error_passive', 'error_warning', 'bus_off'):
        info['state'] = {'stopped': 'STOPPED',
                         'error_passive': 'ERROR-PASSIVE',
                         'error_warning': 'ERROR-WARNING', 'bus_off': 'BUS-OFF'}[problem]
    elif problem == 'tx_warning_count':
        info['berr_counter']['tx'] = 96
    else:
        info['berr_counter']['rx'] = 96
    monkeypatch.setattr(module.subprocess, 'check_output',
                        lambda *args, **kwargs: json.dumps([state]))
    with pytest.raises(RuntimeError):
        module.CanBusCmdVel.check_interface(SimpleNamespace(interface='can0'))


@pytest.mark.parametrize('tx,rx', [(30, 0), (0, 1), (95, 0)])
def test_small_residual_counts_allow_socket_start_but_do_not_permit_movement(monkeypatch, tx, rx):
    state = interface_state()
    state['linkinfo']['info_data']['berr_counter'] = {'tx': tx, 'rx': rx}
    monkeypatch.setattr(module.subprocess, 'check_output', lambda *args, **kwargs: json.dumps([state]))
    instance = SimpleNamespace(interface='can0')
    assert not module.CanBusCmdVel.check_interface(instance)
    assert instance.can_error_counters == {'tx': tx, 'rx': rx}


class FakeBus:
    """Respond like firmware v1 without opening a real adapter."""

    def __init__(self):
        self.sent = []
        self.rx = deque()
        self.auto_reply = True
        self.fail_send = False
        self.closed = False

    def send(self, frame, timeout):
        """Capture outgoing frames and queue immediate register readback."""
        if self.fail_send:
            self.fail_send = False
            raise can.CanError('Simulated write failure')
        self.sent.append(frame)
        if self.auto_reply:
            self.rx.append(can.Message(
                arbitration_id=STATUS_ID, is_extended_id=True,
                data=bytes(frame.data[:4]) + bytes((0, 0, 0, 1))))

    def recv(self, timeout):
        """Return queued frames without blocking."""
        return self.rx.popleft() if self.rx else None

    def shutdown(self):
        """Record cleanup."""
        self.closed = True


@pytest.fixture
def bridge(monkeypatch):
    """Keep all CAN calls fake and ROS traffic in a separate test domain."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '229')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    clock = SimpleNamespace(value=0.0)

    def advance(seconds):
        clock.value += seconds

    monkeypatch.setattr(module, 'time', SimpleNamespace(
        monotonic=lambda: clock.value, sleep=advance))
    bus = FakeBus()
    monkeypatch.setattr(module.can, 'Bus', lambda **kwargs: bus)
    monkeypatch.setattr(module.CanBusCmdVel, 'check_interface', lambda _: True)
    rclpy.init(args=['--ros-args', '-p', 'enable_motion:=true'])
    node = module.CanBusCmdVel()
    node.timer.cancel()
    yield node, bus, clock
    node.close_can()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def command(node, linear=0.0, angular=0.0):
    """Call the real Twist callback."""
    message = Twist()
    message.linear.x = linear
    message.angular.z = angular
    node.cmd_vel_cb(message)


def start(node, clock):
    """Send explicit zero then accept its readback before motion."""
    command(node)
    clock.value = 0.1
    node.timer_callback()
    clock.value = 0.2
    node.timer_callback()


def test_joystick_release_bypasses_comfort_stop_and_requires_new_zero(bridge):
    from dataclasses import replace
    node, bus, clock = bridge
    node.require_joystick_enable = True
    node.enable_sub = SimpleNamespace(topic_name='/joystick_manual/enabled')
    node.control.config = replace(node.control.config, soft_stop_seconds=.5)
    for i in range(1, 11):
        clock.value = i / 10
        node.joystick_enable_cb(Bool(data=True))
        command(node, 0. if i < 4 else .5)
        node.timer_callback()
    assert bytes(bus.sent[-1].data) != encode()
    node.joystick_enable_cb(Bool(data=False))
    command(node, 0.)
    node.timer_callback()
    assert bytes(bus.sent[-1].data) == encode()
    assert not node.control.armed


def test_lost_enable_heartbeat_forces_neutral_even_with_fresh_twist(bridge):
    node, bus, clock = bridge
    node.require_joystick_enable = True
    node.enable_sub = SimpleNamespace(topic_name='/joystick_manual/enabled')
    for i in range(1, 9):
        clock.value = i / 10
        node.joystick_enable_cb(Bool(data=True))
        command(node, 0. if i < 4 else .5)
        node.timer_callback()
    assert bytes(bus.sent[-1].data) != encode()
    clock.value = 1.01
    command(node, .5)
    node.timer_callback()
    assert bytes(bus.sent[-1].data) == encode()
    assert not node.control.armed


def test_real_node_sends_extended_little_endian_and_stops_on_zero(bridge):
    node, bus, clock = bridge
    start(node, clock)
    for index in range(3, 9):
        clock.value = index / 10
        command(node, 0.5)
        node.timer_callback()
    assert node.control.fault is None
    assert bus.sent[-1].arbitration_id == COMMAND_ID
    assert bus.sent[-1].is_extended_id
    assert bytes(bus.sent[-1].data) == encode(b=0x0980)
    command(node, 0.0)
    clock.value = 0.9
    node.timer_callback()
    assert bytes(bus.sent[-1].data) == encode()


def test_residual_counter_recovery_sends_only_neutral_and_discards_old_motion(bridge, monkeypatch):
    node, bus, clock = bridge
    clear = False
    def counters():
        node.can_error_counters = {'tx': 0 if clear else 30, 'rx': 0}
        return clear
    monkeypatch.setattr(node, 'check_interface', counters)
    node.interface_counters_zero = False
    node.last_state_check = -1
    for i in range(1, 6):
        clock.value = i / 10
        command(node, .5)
        node.timer_callback()
        assert bytes(bus.sent[-1].data) == encode()
        assert node.control.fault is None
    clear = True
    node.last_state_check = -1
    clock.value = .6
    command(node, .5)
    node.timer_callback()
    assert node.interface_counters_zero
    clock.value = .7
    command(node, .5)
    node.timer_callback()
    assert all(bytes(frame.data) == encode() for frame in bus.sent)
    clock.value = .8
    command(node, 0.)
    node.timer_callback()
    clock.value = .9
    command(node, .5)
    node.timer_callback()
    assert bytes(bus.sent[-1].data) != encode()


def test_faulted_dac_readback_never_produces_more_motion(bridge):
    node, bus, clock = bridge
    start(node, clock)
    bus.rx.clear()
    bus.rx.append(can.Message(arbitration_id=STATUS_ID, is_extended_id=True,
                              data=bytes.fromhex('ff07ff0708000001')))
    clock.value = 0.3
    command(node, 0.5)
    node.timer_callback()
    assert node.control.fault
    assert bytes(bus.sent[-1].data) == encode()


def test_competing_command_latches_neutral(bridge):
    node, bus, clock = bridge
    start(node, clock)
    bus.rx.append(can.Message(arbitration_id=COMMAND_ID, is_extended_id=True,
                              data=encode(b=0x0FFF)))
    clock.value = 0.3
    command(node, 0.5)
    node.timer_callback()
    assert 'Another CAN command' in node.control.fault
    assert bytes(bus.sent[-1].data) == encode()


def test_error_frame_reports_controller_state_and_still_latches_neutral(bridge):
    node, bus, clock = bridge
    start(node, clock)
    bus.rx.append(can.Message(arbitration_id=4, is_error_frame=True,
                              data=bytes.fromhex('0020000000008001')))
    clock.value = .3
    command(node, .5)
    node.timer_callback()
    assert 'TX_PASSIVE' in node.control.fault
    assert 'TX=128 RX=1' in node.control.fault
    assert bytes(bus.sent[-1].data) == encode()


def test_explicit_reconnect_discards_fault_and_demands_fresh_neutral_ack(bridge, monkeypatch):
    node, old_bus, clock = bridge
    start(node, clock)
    node.control.fail('Test CAN fault')
    new_bus = FakeBus()
    monkeypatch.setattr(module.can, 'Bus', lambda **kwargs: new_bus)
    node.reconnect_neutral()
    assert old_bus.closed
    assert node.can_bus is new_bus
    assert node.control.fault is None
    assert node.control.last_match is None
    assert not node.control.neutral_ack
    for _ in range(3):
        clock.value += .1
        node.timer_callback()
    assert new_bus.sent
    assert all(bytes(frame.data) == encode() for frame in new_bus.sent)


def test_reconnect_is_refused_while_movement_is_requested(bridge):
    node, bus, clock = bridge
    start(node, clock)
    command(node, .5)
    with pytest.raises(RuntimeError, match='Request neutral'):
        node.reconnect_neutral()
    assert not bus.closed


def test_send_failure_attempts_neutral_and_latches(bridge):
    node, bus, clock = bridge
    start(node, clock)
    clock.value = 0.3
    command(node, 0.5)
    bus.fail_send = True
    node.timer_callback()
    assert node.control.fault
    assert bytes(bus.sent[-1].data) == encode()


def test_missing_readback_faults_even_when_input_is_fresh(bridge):
    node, bus, clock = bridge
    start(node, clock)
    bus.rx.clear()
    bus.auto_reply = False
    clock.value = 0.6
    command(node, 0.5)
    node.timer_callback()
    assert node.control.fault
    assert bytes(bus.sent[-1].data) == encode()


def test_shutdown_attempts_only_neutral_and_closes_bus(bridge):
    node, bus, clock = bridge
    start(node, clock)
    before = len(bus.sent)
    node.close_can()
    assert bus.closed
    assert len(bus.sent) > before
    assert all(bytes(frame.data) == encode() for frame in bus.sent[before:])


def test_mixed_axes_are_neutral_in_actual_ros_callback(bridge):
    node, bus, clock = bridge
    start(node, clock)
    clock.value = 0.3
    command(node, 0.5, angular=1.0)
    node.timer_callback()
    assert bytes(bus.sent[-1].data) == encode()
    assert int.from_bytes(bus.sent[-1].data[:2], 'little') == NEUTRAL


@pytest.mark.parametrize('angular,expected', [(0.5, 0x0A00), (-0.5, 0x0600)])
def test_angular_only_uses_observed_a_endpoint_and_stops(bridge, angular, expected):
    node, bus, clock = bridge
    start(node, clock)
    for index in range(3, 11):
        clock.value = index/10
        command(node, angular=angular)
        node.timer_callback()
    assert node.control.fault is None
    assert bytes(bus.sent[-1].data) == encode(a=expected)
    command(node)
    clock.value = 1.1
    node.timer_callback()
    assert bytes(bus.sent[-1].data) == encode()
