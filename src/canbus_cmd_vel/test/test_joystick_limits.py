"""Exercise the actual expanded joystick profile without ROS or a CAN device."""
from dataclasses import fields, replace
from math import ceil
from pathlib import Path

import pytest
import yaml

from canbus_cmd_vel.manual_control import Config, ManualControl, NEUTRAL, encode
from canbus_cmd_vel.joystick_control import JoystickConfig, JoystickDemand


def profile():
    path = Path(__file__).resolve().parents[1] / 'config/joystick_shanwan.yaml'
    parameters = yaml.safe_load(path.read_text())['canbus_cmd_vel']['ros__parameters']
    names = {field.name for field in fields(Config)}
    return Config(**{k: v for k, v in parameters.items() if k in names})


def acknowledge(control, payload, now):
    control.sent(payload, now)
    assert control.feedback(payload[:4] + bytes((0, 0, 0, 1)), now + .001)


def ready():
    control = ManualControl(replace(profile(), enable_motion=True), 0.)
    control.command(0., (), 0.)
    acknowledge(control, encode(), 0.)
    return control


def step(control, linear, angular, now):
    control.command(linear, (), now, angular=angular)
    payload = control.tick(now)
    acknowledge(control, payload, now)
    return tuple(int.from_bytes(payload[i:i+2], 'little') for i in (0, 2))


def settling_steps(control, distance):
    return ceil((distance / control.config.slew_codes_per_second + 0.5) / 0.02)


@pytest.mark.parametrize('linear,angular,expected', [
    (.5, 0., (NEUTRAL, 0x0FFF)),
    (-.5, 0., (NEUTRAL, 0x0000)),
    (0., .5, (0x0C00, NEUTRAL)),
    (0., -.5, (0x0400, NEUTRAL)),
])
def test_full_stick_reaches_observed_drive_and_moderate_turn_limits(linear, angular, expected):
    control = ready()
    previous = (NEUTRAL, NEUTRAL)
    steps = settling_steps(control, max(abs(code - NEUTRAL) for code in expected))
    for i in range(1, steps + 1):
        output = step(control, linear, angular, i * .02)
        changes = [abs(a-b) for a, b in zip(output, previous)]
        assert max(changes) <= 62
        if i == 1:
            assert 0 < max(changes) <= 10
        assert 0x0400 <= output[0] <= 0x0C00
        assert 0 <= output[1] <= 0x0FFF
        previous = output
    assert output == expected


def test_profile_is_disabled_until_explicit_motion_enable():
    assert not profile().enable_motion
    control = ManualControl(profile(), 0.)
    control.command(0., (), 0.)
    acknowledge(control, encode(), 0.)
    for i in range(1, 31):
        assert step(control, .5, 0., i * .02) == (NEUTRAL, NEUTRAL)


@pytest.mark.parametrize('initial', [-.5, .5])
def test_full_range_reversal_uses_ramp_and_no_added_neutral_dwell(initial):
    control = ready()
    steps = settling_steps(control, 0x0FFF - NEUTRAL)
    for i in range(1, steps + 1):
        previous = step(control, initial, 0., i * .02)
    for i in range(steps + 1, steps + settling_steps(control, 0x0FFF) + 1):
        output = step(control, -initial, 0., i * .02)
        assert abs(output[1] - previous[1]) <= 62
        assert control.stopping_since is None
        assert control.transition_neutral_since is None
        previous = output
    assert output == (NEUTRAL, 0x0000 if initial > 0 else 0x0FFF)


@pytest.mark.parametrize('direction', [-1, 1])
def test_partial_analog_and_diagonal_stay_proportional(direction):
    control = ready()
    half = step(control, .25 * direction, 0., .02)
    assert half != (NEUTRAL, NEUTRAL)
    assert control.target_b() == (3328 if direction > 0 else 704)
    adapter = JoystickDemand(JoystickConfig(flexible_directions=True, allow_diagonal=True))
    buttons = [0] * 11
    adapter.update([0., 0.], buttons, 0.)
    buttons[4] = 1
    adapter.update([0., 0.], buttons, .01)
    adapter.update([float(direction), float(direction)], buttons, .02)
    linear, angular, enabled = adapter.read(.02)
    assert enabled and abs(linear) + abs(angular) == .5
    for i in range(2, 82):
        output = step(control, linear, angular, i * .02)
        assert 0x0400 <= output[0] <= 0x0C00
    assert 0 < output[1] < 0x0FFF
    assert 0x0400 < output[0] < 0x0C00


@pytest.mark.parametrize('cause', ['release', 'stale_input', 'missing_feedback'])
def test_full_speed_still_obeys_hard_stop_and_watchdogs(cause):
    control = ready()
    steps = settling_steps(control, 0x0FFF - NEUTRAL)
    for i in range(1, steps + 1):
        step(control, .5, 0., i * .02)
    last_tick = steps * .02
    assert round(control.output_b) == 0x0FFF
    if cause == 'release':
        control.stop_immediately(last_tick + .01)
        now = last_tick + .02
    elif cause == 'stale_input':
        # Fresh feedback must not extend the lifetime of an old command.
        acknowledge(control, encode(b=0x0FFF), last_tick + .29)
        now = last_tick + .32
    else:
        now = last_tick + .4
        control.command(.5, (), now)
    assert control.tick(now) == encode()
    assert not control.armed
    if cause == 'missing_feedback':
        assert control.fault


@pytest.mark.parametrize('changes', [
    {'extended_joystick_limits': 'true'},
    {'extended_joystick_limits': False},
    {'experimental_limits': True},
    {'full_range_dac_test': True},
    {'continuous_drive': False},
    {'continuous_steering': False},
    {'allow_diagonal': False},
    {'left_limit': 0x0C01},
    {'right_limit': 0x03FF},
    {'forward_limit': 0x1000},
    {'reverse_limit': -1},
])
def test_new_profile_cannot_expand_turn_limits_or_bypass_profile_requirements(changes):
    with pytest.raises(ValueError):
        replace(profile(), **changes)
