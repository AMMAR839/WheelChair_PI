"""Real ROS messages/timers from Joy through the bridge, with CAN strictly fake."""
from collections import deque
from pathlib import Path
import time

import can
import pytest
import rclpy
import yaml
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Joy

from canbus_cmd_vel import canbus_cmd_vel_node as bridge
from canbus_cmd_vel.joystick_manual import JoystickManual
from canbus_cmd_vel.manual_control import encode, NEUTRAL, STATUS_ID


class FakeBus:
    def __init__(self):
        self.sent, self.rx = [], deque()

    def send(self, frame, timeout):
        self.sent.append((time.monotonic(), bytes(frame.data)))
        self.rx.append(can.Message(arbitration_id=STATUS_ID, is_extended_id=True,
                                   data=bytes(frame.data[:4]) + bytes((0, 0, 0, 1))))

    def recv(self, timeout):
        return self.rx.popleft() if self.rx else None

    def shutdown(self):
        pass


def test_installed_style_continuous_profile_keeps_forward_during_steering_reversal(monkeypatch):
    """Exercise real ROS callbacks/timers with the actual profile and fake CAN."""
    monkeypatch.setenv('ROS_DOMAIN_ID', '227')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    bus=FakeBus()
    monkeypatch.setattr(bridge.can, 'Bus', lambda **kwargs:bus)
    monkeypatch.setattr(bridge.CanBusCmdVel, 'check_interface', lambda _:True)
    config=Path(__file__).resolve().parents[1]/'config/joystick_shanwan.yaml'
    params = yaml.safe_load(config.read_text())['canbus_cmd_vel']['ros__parameters']
    rclpy.init(args=['--ros-args','--params-file',str(config),'-p','enable_motion:=true',
        '-r','/joystick_preview/cmd_vel:=/cmd_vel_joystick',
        '-r','/joystick_preview/enabled:=/joystick_manual/enabled'])
    executor=SingleThreadedExecutor()
    node,adapter=bridge.CanBusCmdVel(),JoystickManual()
    source=rclpy.create_node('synthetic_continuous_joystick')
    publisher=source.create_publisher(Joy,'/joy',1)
    state={'x':0.,'y':0.,'lb':False,'stop':False}

    def publish():
        msg=Joy();msg.header.stamp=source.get_clock().now().to_msg()
        msg.axes=[state['x'],state['y']]
        msg.buttons=[0]*11;msg.buttons[4]=int(state['lb'])
        msg.buttons[1]=int(state['stop'])
        publisher.publish(msg)

    timer=source.create_timer(.02,publish)
    for item in (node,adapter,source):executor.add_node(item)

    def pump(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:executor.spin_once(timeout_sec=.005)

    try:
        assert node.control.config.continuous_steering
        assert node.control.config.continuous_drive
        assert node.control.config.ramp_profile=='s_curve'
        slew = node.control.config.slew_codes_per_second
        assert slew == params['slew_codes_per_second']
        assert node.control.config.ramp_time_constant==.025
        assert not node.control.config.full_range_dac_test
        assert node.control.config.extended_joystick_limits
        assert (node.control.config.forward_limit, node.control.config.reverse_limit,
                node.control.config.left_limit, node.control.config.right_limit) == (
                    0x0FFF, 0x0000, 0x0C00, 0x0400)
        assert node.timer.timer_period_ns==20_000_000
        pump(.5);state['lb']=True;pump(.2)
        state.update(x=-.8,y=.8);pump(1.)
        assert int.from_bytes(bus.sent[-1][1][:2],'little')<NEUTRAL
        for x in (.8,-.8):
            begin=len(bus.sent);state['x']=x;pump(max(1., 0x0800 / slew + .2))
            values=[(int.from_bytes(p[:2],'little'),int.from_bytes(p[2:4],'little'))
                    for _,p in bus.sent[begin:]]
            assert values and all(b>NEUTRAL for a,b in values)
            assert (values[-1][0]-NEUTRAL)*x>0
            assert node.control.transition_neutral_since is None
            assert node.control.stopping_since is None
            assert node.control.fault is None
        for y in (-.8,.8):
            begin=len(bus.sent);state['y']=y;pump(max(1., 0x0FFF / slew + .2))
            values=[(int.from_bytes(p[:2],'little'),int.from_bytes(p[2:4],'little'))
                    for _,p in bus.sent[begin:]]
            assert values and all(a<NEUTRAL for a,b in values)
            assert (values[-1][1]-NEUTRAL)*y>0
            assert node.control.transition_neutral_since is None
            assert node.control.stopping_since is None
            assert not node.control.vector_reversal
            assert node.control.fault is None
        state['lb']=False;pump(.12)
        assert bus.sent[-1][1]==encode()
        assert not node.control.armed
        state.update(x=0.,y=0.);pump(.15)
        state['lb']=True;pump(.15)
        state.update(x=.8,y=.8);pump(.7)
        assert bus.sent[-1][1]!=encode()
        state['stop']=True;pump(.12)
        assert bus.sent[-1][1]==encode()
        assert not node.control.armed
        state.update(x=0.,y=0.,lb=False,stop=False);pump(.15)
        state['lb']=True;pump(.15)
        state.update(x=.8,y=.8);pump(.7)
        assert bus.sent[-1][1]!=encode()
        timer.cancel();pump(.35)
        assert bus.sent[-1][1]==encode()
        assert not node.control.armed
    finally:
        timer.cancel();node.close_can()
        for item in (source,adapter,node):
            executor.remove_node(item);item.destroy_node()
        executor.shutdown();rclpy.shutdown()


def test_joy_proportional_input_soft_stop_release_and_connection_loss(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '226')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    bus = FakeBus()
    monkeypatch.setattr(bridge.can, 'Bus', lambda **kwargs: bus)
    monkeypatch.setattr(bridge.CanBusCmdVel, 'check_interface', lambda _: True)
    rclpy.init(args=['--ros-args', '-p', 'enable_motion:=true',
                    '-p', 'require_joystick_enable:=true',
                    '-p', 'soft_stop_seconds:=0.5',
                    '-p', 'forward_limit:=2816',
                    '-r', '/joystick_preview/cmd_vel:=/cmd_vel_manual',
                    '-r', '/joystick_preview/enabled:=/joystick_manual/enabled'])
    executor = SingleThreadedExecutor()
    node = bridge.CanBusCmdVel()
    adapter = JoystickManual()
    source = rclpy.create_node('fake_joystick_source')
    state = {'y': 0., 'enable': False}
    publisher = source.create_publisher(Joy, '/joy', 1)
    def publish():
        msg = Joy()
        msg.header.stamp = source.get_clock().now().to_msg()
        msg.axes = [0., state['y'], 0., 0., 0., 0.]
        msg.buttons = [0]*11
        msg.buttons[4] = int(state['enable'])
        publisher.publish(msg)
    timer = source.create_timer(.05, publish)
    for item in (node, adapter, source):
        executor.add_node(item)
    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.01)
    try:
        pump(.5)
        state['enable'] = True
        pump(.3)
        state['y'] = 1.
        pump(1.)
        assert bus.sent[-1][1] == encode(b=0x0B00)
        state['y'] = 0.
        pump(.18)
        slowing = int.from_bytes(bus.sent[-1][1][2:4], 'little')
        assert NEUTRAL < slowing < 0x0B00
        pump(.6)
        assert bus.sent[-1][1] == encode()
        state['y'] = .56
        pump(.8)
        assert bus.sent[-1][1] == encode(b=0x0A40)
        state['enable'] = False
        pump(.18)
        assert bus.sent[-1][1] == encode()
        state['enable'] = True
        pump(.3)
        assert bus.sent[-1][1] == encode()  # Cannot restart while held off-center.
        state.update(y=0., enable=False)
        pump(.2)
        state['enable'] = True
        pump(.3)
        state['y'] = 1.
        pump(.8)
        assert bus.sent[-1][1] != encode()
        timer.cancel()  # Joystick source dies; adapter/bridge timers still run.
        pump(.4)
        assert bus.sent[-1][1] == encode()
        assert not adapter.demand.armed
        assert node.control.fault is None
    finally:
        timer.cancel()
        node.close_can()
        for item in (source, adapter, node):
            executor.remove_node(item)
            item.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


def test_flexible_joy_reverses_changes_axis_and_cancels_pending_on_source_loss(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '226')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    bus = FakeBus()
    monkeypatch.setattr(bridge.can, 'Bus', lambda **kwargs: bus)
    monkeypatch.setattr(bridge.CanBusCmdVel, 'check_interface', lambda _: True)
    rclpy.init(args=['--ros-args', '-p', 'enable_motion:=true',
                    '-p', 'require_joystick_enable:=true',
                    '-p', 'soft_stop_seconds:=0.5',
                    '-p', 'automatic_direction_change:=true',
                    '-p', 'flexible_directions:=true',
                    '-p', 'forward_limit:=2816', '-p', 'left_limit:=2816',
                    '-r', '/joystick_preview/cmd_vel:=/cmd_vel_manual',
                    '-r', '/joystick_preview/enabled:=/joystick_manual/enabled'])
    executor = SingleThreadedExecutor()
    node, adapter = bridge.CanBusCmdVel(), JoystickManual()
    source = rclpy.create_node('fake_flexible_joystick_source')
    state = {'x': 0., 'y': 0., 'enable': False}
    publisher = source.create_publisher(Joy, '/joy', 1)

    def publish():
        msg = Joy()
        msg.header.stamp = source.get_clock().now().to_msg()
        msg.axes = [state['x'], state['y'], 0., 0., 0., 0.]
        msg.buttons = [0]*11
        msg.buttons[4] = int(state['enable'])
        publisher.publish(msg)

    timer = source.create_timer(.05, publish)
    for item in (node, adapter, source):
        executor.add_node(item)

    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.01)

    try:
        pump(.5)
        state['enable'] = True
        pump(.3)
        state['y'] = 1.
        pump(1.)
        assert bus.sent[-1][1] == encode(b=0x0B00)
        for x, y, endpoint in ((0., -1., encode(b=0x0600)),
                               (1., 0., encode(a=0x0B00)),
                               (-1., 0., encode(a=0x0600))):
            begin = len(bus.sent)
            state.update(x=x, y=y)
            pump(1.8)
            segment = bus.sent[begin:]
            assert any(payload == encode() for _, payload in segment)
            assert segment[-1][1] == endpoint
            assert adapter.demand.armed and node.control.fault is None
            assert all(payload[:2] == encode()[:2] or payload[2:4] == encode()[2:4]
                       for _, payload in segment)
        state.update(x=0., y=1.)
        pump(.15)  # Request another direction, then lose the joystick during the handover.
        timer.cancel()
        pump(.5)
        assert bus.sent[-1][1] == encode()
        assert not node.control.armed
        assert node.control.transition_neutral_since is None
        assert node.control.stopping_since is None
    finally:
        timer.cancel()
        node.close_can()
        for item in (source, adapter, node):
            executor.remove_node(item)
            item.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


@pytest.mark.parametrize('smooth', [False, True])
def test_responsive_diagonal_pipeline_blends_axes_and_stops_on_lb_release(monkeypatch, smooth):
    monkeypatch.setenv('ROS_DOMAIN_ID', '226')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    bus = FakeBus()
    monkeypatch.setattr(bridge.can, 'Bus', lambda **kwargs: bus)
    monkeypatch.setattr(bridge.CanBusCmdVel, 'check_interface', lambda _: True)
    rclpy.init(args=['--ros-args', '-p', 'enable_motion:=true',
                    '-p', 'require_joystick_enable:=true',
                    '-p', 'soft_stop_seconds:=0.2',
                    '-p', 'neutral_dwell_seconds:=0.1',
                    '-p', 'automatic_direction_change:=true',
                    '-p', 'flexible_directions:=true', '-p', 'allow_diagonal:=true',
                    '-p', 'can_publish_hz:=' + ('50.0' if smooth else '20.0'),
                    '-p', 'ramp_profile:=' + ('s_curve' if smooth else 'linear'),
                    '-p', 'ramp_time_constant:=0.025', '-p', 'publish_hz:=50.0',
                    '-p', 'slew_codes_per_second:=2048.0',
                    '-p', 'forward_limit:=2816', '-p', 'reverse_limit:=1280',
                    '-p', 'left_limit:=2816', '-p', 'right_limit:=1280',
                    '-r', '/joystick_preview/cmd_vel:=/cmd_vel_manual',
                    '-r', '/joystick_preview/enabled:=/joystick_manual/enabled'])
    executor = SingleThreadedExecutor()
    node, adapter = bridge.CanBusCmdVel(), JoystickManual()
    source = rclpy.create_node('fake_diagonal_joystick_source')
    state = {'x': 0., 'y': 0., 'enable': False}
    publisher = source.create_publisher(Joy, '/joy', 1)

    def publish():
        msg = Joy()
        msg.header.stamp = source.get_clock().now().to_msg()
        msg.axes = [state['x'], state['y'], 0., 0., 0., 0.]
        msg.buttons = [0]*11
        msg.buttons[4] = int(state['enable'])
        publisher.publish(msg)

    timer = source.create_timer(.025, publish)
    for item in (node, adapter, source):
        executor.add_node(item)

    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.005)

    try:
        assert node.timer.timer_period_ns == (20_000_000 if smooth else 50_000_000)
        assert adapter.timer.timer_period_ns == 20_000_000
        pump(.6)
        state['enable'] = True
        pump(.3)
        state['y'] = 1.
        pump(.7)
        assert bus.sent[-1][1] == encode(b=0x0B00)
        start = len(bus.sent)
        state.update(x=-1., y=0.)
        pump(.7)
        segment = bus.sent[start:]
        assert all(p != encode() for _, p in segment)
        assert bus.sent[-1][1] == encode(a=0x0500)
        assert any(int.from_bytes(p[:2], 'little') < NEUTRAL <
                   int.from_bytes(p[2:4], 'little') for _, p in segment)
        for x, y in ((-1., 1.), (1., 1.), (1., -1.), (-1., -1.)):
            state.update(x=x, y=y)
            pump(1.6 if smooth else 1.)
            payload = bus.sent[-1][1]
            a, b = int.from_bytes(payload[:2], 'little'), int.from_bytes(payload[2:4], 'little')
            assert (a - NEUTRAL) * x > 0 and (b - NEUTRAL) * y > 0
            assert abs(adapter.demand.output[0]) + abs(adapter.demand.output[1]) <= .5
            assert node.control.fault is None
        state['enable'] = False
        pump(.15)
        assert bus.sent[-1][1] == encode()
        assert not node.control.armed
        state.update(x=0., y=0.)
        pump(.15)
        state['enable'] = True
        pump(.2)
        state.update(x=.8, y=.8)
        pump(.6)
        assert bus.sent[-1][1] != encode()
        timer.cancel()
        pump(.35)
        assert bus.sent[-1][1] == encode()
        assert not node.control.armed
        assert not node.control.vector_reversal
    finally:
        timer.cancel()
        node.close_can()
        for item in (source, adapter, node):
            executor.remove_node(item)
            item.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
