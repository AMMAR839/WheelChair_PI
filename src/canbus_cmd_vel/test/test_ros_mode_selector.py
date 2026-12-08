"""Exercise real ROS selection/cancellation with synthetic Joy; never opens CAN."""
import time
from collections import deque
from pathlib import Path

import pytest

pytest.importorskip('rclpy')
import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from canbus_cmd_vel.joystick_modes import JoystickModes


def test_ros_auto_without_lb_manual_takeover_cancel_and_connection_loss(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '228')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init(args=['--ros-args', '-p', 'allow_autonomy:=true', '-p', 'cancel_navigation:=true'])
    selector = JoystickModes()
    source = rclpy.create_node('synthetic_modes_backend')
    executor = SingleThreadedExecutor()
    executor.add_node(source); executor.add_node(selector)
    joy_pub = source.create_publisher(Joy, '/joy', 1)
    auto_pub = source.create_publisher(TwistStamped, '/autonomy/normalized_demand', 1)
    ready_pub = source.create_publisher(Bool, '/autonomy/ready', 1)
    state = {'y':0., 'lb':False, 'auto':False, 'manual':False,
             'joy_on':True, 'auto_on':True, 'invalid_auto':False}
    seen = {'mode':None, 'linear':0., 'enabled':False, 'requested':False, 'cancels':0}

    def output(msg):
        seen['linear'] = msg.linear.x
    source.create_subscription(Twist, '/joystick_modes_preview/cmd_vel', output, 1)
    source.create_subscription(Bool, '/joystick_modes_preview/enabled',
                               lambda m: seen.update(enabled=m.data), 1)
    source.create_subscription(String, '/control/mode', lambda m: seen.update(mode=m.data), 1)
    source.create_subscription(Bool, '/autonomy/requested',
                               lambda m: seen.update(requested=m.data), 1)
    def cancel(request, response):
        assert list(request.goal_info.goal_id.uuid) == [0]*16
        seen['cancels'] += 1
        return response
    source.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', cancel)

    def publish():
        stamp = source.get_clock().now().to_msg()
        if state['joy_on']:
            msg = Joy(); msg.header.stamp = stamp
            msg.axes = [0., state['y']]; msg.buttons = [0]*11
            msg.buttons[4] = int(state['lb']); msg.buttons[3] = int(state['auto'])
            msg.buttons[2] = int(state['manual'])
            joy_pub.publish(msg)
        ready_pub.publish(Bool(data=True))
        if state['auto_on']:
            msg = TwistStamped(); msg.header.stamp = stamp; msg.header.frame_id = 'base_link'
            msg.twist.linear.x = .25
            if state['invalid_auto']:
                msg.twist.linear.y = .1
            auto_pub.publish(msg)
    timer = source.create_timer(.02, publish)
    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.002)
    def activate():
        state.update(y=0., lb=False, auto=False, manual=False,
                     joy_on=True, auto_on=True, invalid_auto=False)
        pump(.08)
        state['auto'] = True; pump(.06)
        state['auto'] = False; pump(.3)
        assert seen['mode'] == 'AUTO' and seen['enabled'] and seen['linear'] == .25
        assert not state['lb'] and seen['requested']
    try:
        pump(.5)
        activate()
        state['manual'] = True; pump(.12)
        assert seen['mode'] == 'MANUAL' and seen['linear'] == 0. and not seen['enabled']
        assert not seen['requested'] and seen['cancels'] == 1
        state['manual'] = False; state['lb'] = True; pump(.08)
        state['y'] = 1.; pump(.08)
        assert seen['linear'] == .5 and seen['enabled']
        activate()
        state['y'] = -1.; pump(.12)
        assert seen['mode'] == 'MANUAL' and seen['linear'] == 0. and not seen['enabled']
        assert seen['cancels'] == 2
        activate()
        state['auto_on'] = False; pump(.35)
        assert seen['mode'] == 'MANUAL' and not seen['enabled']
        activate()
        state['invalid_auto'] = True; pump(.1)
        assert seen['mode'] == 'MANUAL' and not seen['enabled']
        activate()
        state['joy_on'] = False; pump(.35)
        assert seen['mode'] == 'MANUAL' and not seen['enabled'] and seen['linear'] == 0.
        state['joy_on'] = True; pump(.12)
        assert seen['mode'] == 'MANUAL'  # No autonomous resumption on reconnect.
    finally:
        timer.cancel(); selector.stop()
        for node in (selector, source):
            executor.remove_node(node); node.destroy_node()
        executor.shutdown(); rclpy.shutdown()


def test_selector_arms_real_bridge_without_lb_and_manual_overrides_with_fake_can(monkeypatch):
    can = pytest.importorskip('can')
    from canbus_cmd_vel import canbus_cmd_vel_node as bridge
    from canbus_cmd_vel.manual_control import NEUTRAL, STATUS_ID, encode
    class FakeBus:
        def __init__(self):
            self.sent, self.rx = [], deque()
        def send(self, msg, timeout):
            self.sent.append(bytes(msg.data))
            self.rx.append(can.Message(arbitration_id=STATUS_ID, is_extended_id=True,
                data=bytes(msg.data[:4])+bytes((0,0,0,1))))
        def recv(self, timeout):
            return self.rx.popleft() if self.rx else None
        def shutdown(self):
            pass
    bus = FakeBus()
    monkeypatch.setattr(bridge.can, 'Bus', lambda **kw: bus)
    monkeypatch.setattr(bridge.CanBusCmdVel, 'check_interface', lambda _: True)
    monkeypatch.setenv('ROS_DOMAIN_ID', '225')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    config = Path(__file__).resolve().parents[1]/'config/joystick_shanwan.yaml'
    rclpy.init(args=['--ros-args', '--params-file', str(config),
        '-p', 'allow_autonomy:=true', '-p', 'enable_motion:=true',
        '-r', '/joystick_modes_preview/cmd_vel:=/cmd_vel_joystick',
        '-r', '/joystick_modes_preview/enabled:=/joystick_manual/enabled'])
    selector, driver = JoystickModes(), bridge.CanBusCmdVel()
    source = rclpy.create_node('synthetic_modes_bridge')
    executor = SingleThreadedExecutor()
    for node in (source, selector, driver):
        executor.add_node(node)
    joy_pub = source.create_publisher(Joy, '/joy', 1)
    auto_pub = source.create_publisher(TwistStamped, '/autonomy/normalized_demand', 1)
    ready_pub = source.create_publisher(Bool, '/autonomy/ready', 1)
    state = {'auto':False, 'lb':False, 'y':0., 'on':True, 'paused':False}
    def publish():
        if not state['on']:
            return
        stamp = source.get_clock().now().to_msg()
        joy = Joy(); joy.header.stamp = stamp; joy.axes = [0., state['y']]
        joy.buttons = [0]*11; joy.buttons[3] = int(state['auto']); joy.buttons[4] = int(state['lb'])
        joy_pub.publish(joy)
        ready_pub.publish(Bool(data=True))
        command = TwistStamped(); command.header.stamp = stamp; command.header.frame_id = 'base_link'
        command.twist.linear.x = 0. if state['paused'] else .25
        auto_pub.publish(command)
    timer = source.create_timer(.02, publish)
    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.002)
    config_values = driver.control.config
    auto_target = round(config_values.forward_start +
                        (.25 / config_values.input_full_scale) *
                        (config_values.forward_limit - config_values.forward_start))

    def wait_for_dac(target):
        current = int.from_bytes(bus.sent[-1][2:4], 'little')
        travel = abs(current - target) / config_values.slew_codes_per_second
        deadline = time.monotonic() + travel + 1.
        while bus.sent[-1] != encode(b=target) and time.monotonic() < deadline:
            pump(.04)
        assert bus.sent[-1] == encode(b=target)

    try:
        pump(.5); state['auto'] = True; pump(.06); state['auto'] = False
        wait_for_dac(auto_target)
        assert selector.control.mode == 'AUTO' and not state['lb']
        assert driver.control.fault is None
        state['paused'] = True; pump(.09)
        assert selector.control.auto_requested and selector.control.mode == 'AUTO'
        assert bus.sent[-1] == encode() and not driver.control.armed
        state['paused'] = False; pump(.06)
        assert bus.sent[-1] == encode()
        wait_for_dac(auto_target)
        state['lb'] = True; pump(.08)
        state['y'] = -1.; pump(.12)
        assert selector.control.mode == 'MANUAL'
        assert NEUTRAL < int.from_bytes(bus.sent[-1][2:4], 'little') < auto_target
        wait_for_dac(config_values.reverse_limit)
        assert driver.control.fault is None
        assert int.from_bytes(bus.sent[-1][:2], 'little') == NEUTRAL
        state['on'] = False; pump(.35)
        assert bus.sent[-1] == encode() and not driver.control.armed
    finally:
        timer.cancel(); selector.stop(); driver.close_can()
        for node in (selector, driver, source):
            executor.remove_node(node); node.destroy_node()
        executor.shutdown(); rclpy.shutdown()
