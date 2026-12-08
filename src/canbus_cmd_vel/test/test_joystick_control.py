"""Exercise operator interlocks and comfort stopping without opening CAN."""
from dataclasses import replace
import math

import pytest

from canbus_cmd_vel.joystick_control import JoystickConfig, JoystickDemand
from canbus_cmd_vel.manual_control import Config, ManualControl, NEUTRAL, encode


def sample(demand, x=0., y=0., enable=False, stop=False, now=0.):
    buttons = [0] * 11
    buttons[4], buttons[1] = int(enable), int(stop)
    demand.update([x, y, 0., 0., 0., 0.], buttons, now)
    return demand.read(now)


def armed():
    demand = JoystickDemand(JoystickConfig())
    assert sample(demand) == (0., 0., False)
    assert sample(demand, enable=True, now=.01) == (0., 0., True)
    return demand


def test_no_start_with_enable_held_or_stick_deflected():
    demand = JoystickDemand(JoystickConfig())
    assert sample(demand, y=1, enable=True) == (0., 0., False)
    assert sample(demand, enable=True) == (0., 0., False)
    assert sample(demand, y=1) == (0., 0., False)
    assert sample(demand, y=1, enable=True) == (0., 0., False)
    sample(demand)
    sample(demand, enable=True)
    assert sample(demand, y=1, enable=True) == (.5, 0., True)


def test_proportional_demand_deadzone_and_one_axis_lock():
    demand = armed()
    assert sample(demand, x=.05, y=.1, enable=True) == (0., 0., True)
    slow = sample(demand, y=.56, enable=True)
    assert slow == pytest.approx((.25, 0., True))
    assert sample(demand, y=1., x=.5, enable=True) == (.5, 0., True)
    assert sample(demand, y=.3, x=1., enable=True)[1] == 0  # Axis cannot switch mid-motion.
    sample(demand, enable=True)
    assert sample(demand, x=1., enable=True) == (0., .5, True)


def test_reversal_requires_center():
    demand = armed()
    sample(demand, y=1., enable=True)
    assert sample(demand, y=-1., enable=True) == (0., 0., True)
    assert sample(demand, y=-1., enable=True) == (0., 0., True)
    sample(demand, enable=True)
    assert sample(demand, y=-1., enable=True) == (-.5, 0., True)


@pytest.mark.parametrize('event', ['release', 'stop', 'stale', 'invalid', 'unplug'])
def test_abnormal_stop_disables_and_requires_release_center_again(event):
    demand = armed()
    sample(demand, y=1., enable=True, now=.1)
    if event == 'release':
        sample(demand, y=1., now=.11)
    elif event == 'stop':
        sample(demand, y=1., enable=True, stop=True, now=.11)
    elif event == 'stale':
        demand.read(.31)
    elif event == 'invalid':
        demand.update([math.nan, 0], [0]*11, .11)
    else:
        demand.update([], [], .11)
    assert demand.output == (0., 0., False)
    assert sample(demand, y=1., enable=True, now=.4) == (0., 0., False)
    assert sample(demand, enable=True, now=.41) == (0., 0., False)
    sample(demand, now=.42)
    sample(demand, enable=True, now=.43)
    assert sample(demand, y=1., enable=True, now=.44) == (.5, 0., True)


@pytest.mark.parametrize('parameters', [
    {'linear_axis': -1}, {'linear_axis': 0}, {'enable_button': -1},
    {'stop_button': 4}, {'linear_sign': 0.}, {'freshness': 3.},
    {'deadzone': .5}, {'full_scale': math.nan},
])
def test_invalid_mapping_rejected(parameters):
    with pytest.raises(ValueError):
        JoystickConfig(**parameters)


def feedback(control, payload, now):
    control.sent(payload, now)
    assert control.feedback(payload[:4] + bytes((0, 0, 0, 1)), now + .001)


def moving(linear=.5, angular=0.):
    control = ManualControl(Config(enable_motion=True, soft_stop_seconds=.5), 0.)
    control.command(0., (), 0.)
    feedback(control, encode(), 0.)
    for i in range(1, 7):
        now = i / 10
        control.command(linear, (), now, angular=angular)
        payload = control.tick(now)
        feedback(control, payload, now)
    return control


@pytest.mark.parametrize('linear,angular', [(.5, 0), (-.5, 0), (0, .5), (0, -.5)])
def test_center_ramps_monotonically_to_neutral_with_a_fixed_deadline(linear, angular):
    control = moving(linear, angular)
    values = []
    for i in range(7, 14):
        now = i / 10
        control.command(0., (), now)
        payload = control.tick(now)
        values.append(abs(int.from_bytes(payload[:2], 'little') - NEUTRAL) +
                      abs(int.from_bytes(payload[2:4], 'little') - NEUTRAL))
        feedback(control, payload, now)
    assert values[0] > 0
    assert all(b <= a for a, b in zip(values, values[1:]))
    assert values[-1] == 0
    assert control.stopping_since is None


def test_input_during_soft_stop_cannot_reverse_or_restart_without_center():
    control = moving()
    control.command(0., (), .7)
    for i in range(8, 14):
        now = i / 10
        control.command(-.5, (), now)
        payload = control.tick(now)
        assert int.from_bytes(payload[2:4], 'little') >= NEUTRAL
        feedback(control, payload, now)
    assert payload == encode()
    assert not control.armed


@pytest.mark.parametrize('reason', ['disable', 'can_fault', 'lost_input', 'disabled_motion'])
def test_faults_and_disable_bypass_soft_stop(reason):
    control = moving()
    control.command(0., (), .7)
    assert control.tick(.7) != encode()
    feedback(control, control.tick(.7), .7)
    if reason == 'disable':
        control.stop_immediately(.71)
    elif reason == 'can_fault':
        control.fail('Simulated CAN fault')
    elif reason == 'disabled_motion':
        control.config = replace(control.config, enable_motion=False)
    if reason == 'lost_input':
        feedback(control, encode(), 1.01)
        assert control.tick(1.02) == encode()
    else:
        assert control.tick(.72) == encode()
    assert control.stopping_since is None


@pytest.mark.parametrize('value', [-.1, 1.1, math.nan])
def test_comfort_stop_is_bounded(value):
    with pytest.raises(ValueError):
        Config(soft_stop_seconds=value)


def test_flexible_stick_can_reverse_and_change_axis_without_releasing_enable():
    demand = JoystickDemand(JoystickConfig(flexible_directions=True))
    sample(demand)
    sample(demand, enable=True)
    assert sample(demand, y=1., enable=True) == (.5, 0., True)
    assert sample(demand, y=-1., enable=True) == (-.5, 0., True)
    assert sample(demand, x=1., enable=True) == (0., .5, True)
    assert sample(demand, x=-1., enable=True) == (0., -.5, True)


def test_flexible_axis_hysteresis_avoids_diagonal_chatter():
    demand = JoystickDemand(JoystickConfig(flexible_directions=True))
    sample(demand)
    sample(demand, enable=True)
    sample(demand, y=.8, x=.7, enable=True)
    assert sample(demand, y=.75, x=.8, enable=True)[1] == 0
    assert sample(demand, y=.4, x=.9, enable=True)[0] == 0


def flexible_moving(linear=.5, angular=0.):
    control = moving(linear, angular)
    control.config = replace(control.config, automatic_direction_change=True)
    return control


DIRECTIONS = [(.5, 0.), (-.5, 0.), (0., .5), (0., -.5)]


@pytest.mark.parametrize('old,new', [(a, b) for a in DIRECTIONS for b in DIRECTIONS if a != b])
def test_flexible_transition_stops_confirms_neutral_then_resumes_fresh_demand(old, new):
    control = flexible_moving(*old)
    neutral_times = []
    saw_new_direction = False
    for i in range(7, 26):
        now = i / 10
        control.command(new[0], (), now, angular=new[1])
        payload = control.tick(now)
        a, b = int.from_bytes(payload[:2], 'little'), int.from_bytes(payload[2:4], 'little')
        assert a == NEUTRAL or b == NEUTRAL
        if payload == encode():
            neutral_times.append(now)
        direction = (1 if b > NEUTRAL else -1 if b < NEUTRAL else 0,
                     1 if a > NEUTRAL else -1 if a < NEUTRAL else 0)
        wanted = tuple(1 if v > 0 else -1 if v < 0 else 0 for v in new)
        if direction == wanted:
            assert neutral_times
            assert now - neutral_times[0] >= control.config.neutral_dwell_seconds - 1e-9
            saw_new_direction = True
        feedback(control, payload, now)
    assert saw_new_direction
    assert control.armed and control.fault is None


def test_latest_fresh_request_replaces_direction_queued_during_stop():
    control = flexible_moving()
    control.command(-.5, (), .7)
    feedback(control, control.tick(.7), .7)
    for i in range(8, 25):
        now = i / 10
        control.command(0., (), now, angular=.5)
        payload = control.tick(now)
        assert int.from_bytes(payload[2:4], 'little') >= NEUTRAL  # No obsolete reverse command.
        feedback(control, payload, now)
    assert int.from_bytes(payload[:2], 'little') > NEUTRAL


@pytest.mark.parametrize('cause', ['release', 'stale', 'fault'])
def test_flexible_pending_motion_is_erased_on_disable_stale_or_fault(cause):
    control = flexible_moving()
    control.command(-.5, (), .7)
    feedback(control, control.tick(.7), .7)
    if cause == 'release':
        control.stop_immediately(.71)
    elif cause == 'fault':
        control.fail('Simulated fault during direction change')
    else:
        feedback(control, encode(), 1.01)
        assert control.tick(1.02) == encode()
    for i in range(11, 18):
        now = i / 10
        control.command(-.5, (), now)
        payload = control.tick(now)
        assert payload == encode()
        feedback(control, payload, now)
    assert not control.armed


def test_flexible_handover_requires_new_neutral_readback():
    control = flexible_moving()
    for i in range(7, 14):
        now = i / 10
        control.command(-.5, (), now)
        payload = control.tick(now)
        control.sent(payload, now)
        if payload != encode():
            control.feedback(payload[:4] + bytes((0, 0, 0, 1)), now + .001)
    assert payload == encode()
    assert not control.neutral_ack
    control.command(-.5, (), 1.4)
    assert control.tick(1.4) == encode()


@pytest.mark.parametrize('parameters', [
    {'automatic_direction_change': True},
    {'neutral_dwell_seconds': 0.}, {'neutral_dwell_seconds': math.nan},
])
def test_invalid_automatic_transition_configuration_rejected(parameters):
    with pytest.raises(ValueError):
        Config(**parameters)
