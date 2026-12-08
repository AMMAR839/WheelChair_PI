"""Eight-direction demand, response timing and reversal interlocks; no CAN."""
from dataclasses import replace
import math

import pytest

from canbus_cmd_vel.joystick_control import JoystickConfig, JoystickDemand
from canbus_cmd_vel.manual_control import Config, ManualControl, NEUTRAL, encode


def profile(**changes):
    return replace(Config(enable_motion=True, allow_diagonal=True,
                          automatic_direction_change=True, soft_stop_seconds=.2,
                          neutral_dwell_seconds=.1, slew_codes_per_second=2048.,
                          forward_limit=0x0B00, reverse_limit=0x0500,
                          left_limit=0x0B00, right_limit=0x0500), **changes)


def ack(control, payload, now):
    control.sent(payload, now)
    assert control.feedback(payload[:4] + bytes((0, 0, 0, 1)), now + .001)


def ready(**changes):
    control = ManualControl(profile(**changes), 0.)
    control.command(0., (), 0.)
    ack(control, encode(), 0.)
    return control


def step(control, demand, now, feedback=True):
    control.command(demand[0], (), now, angular=demand[1])
    payload = control.tick(now)
    if feedback:
        ack(control, payload, now)
    return payload


def values(payload):
    return (int.from_bytes(payload[:2], 'little'),
            int.from_bytes(payload[2:4], 'little'))


DIRECTIONS = ((.5, 0.), (.25, -.25), (0., -.5), (-.25, -.25),
              (-.5, 0.), (-.25, .25), (0., .5), (.25, .25))


@pytest.mark.parametrize('x,y', [(x, y) for x in (-1., 0., 1.)
                                for y in (-1., 0., 1.) if x or y])
def test_stick_supports_all_eight_directions_with_one_total_budget(x, y):
    demand = JoystickDemand(JoystickConfig(flexible_directions=True, allow_diagonal=True))
    buttons = [0] * 11
    demand.update([0., 0.], buttons, 0.)
    buttons[4] = 1
    demand.update([0., 0.], buttons, .01)
    demand.update([x, y], buttons, .02)
    linear, angular, enabled = demand.read(.02)
    assert enabled
    assert math.copysign(1, linear) == math.copysign(1, y) if y else linear == 0
    assert math.copysign(1, angular) == math.copysign(1, x) if x else angular == 0
    assert abs(linear) + abs(angular) <= .5
    if x and y:
        assert abs(linear) == abs(angular) == .25


@pytest.mark.parametrize('demand', DIRECTIONS)
def test_bridge_outputs_correct_channel_polarities_and_bounded_steps(demand):
    control = ready()
    previous = (NEUTRAL, NEUTRAL)
    for i in range(1, 12):
        current = values(step(control, demand, i * .05))
        assert all(abs(a - b) <= 104 for a, b in zip(previous, current))
        assert 0x0500 <= current[0] <= 0x0B00
        assert 0x0500 <= current[1] <= 0x0B00
        previous = current
    for output, request in zip(current, (demand[1], demand[0])):
        assert (output > NEUTRAL) == (request > 0)
        assert (output < NEUTRAL) == (request < 0)
    assert control.fault is None and control.armed


def test_forward_threshold_is_reached_in_200ms_and_full_target_in_400ms():
    control = ready()
    outputs = [values(step(control, (.5, 0.), i * .05))[1] for i in range(1, 9)]
    assert outputs[2] < 0x0980 <= outputs[3]
    assert outputs[-1] == 0x0B00


def test_forward_to_turn_blends_without_full_neutral_or_dwell():
    control = ready()
    for i in range(1, 11):
        step(control, (.5, 0.), i * .05)
    outputs = []
    for i in range(11, 21):
        outputs.append(step(control, (0., -.5), i * .05))
        assert control.stopping_since is None
        assert control.transition_neutral_since is None
    assert all(p != encode() for p in outputs)
    assert values(outputs[0])[0] < NEUTRAL < values(outputs[0])[1]
    assert values(outputs[-1]) == (0x0500, NEUTRAL)


def test_brief_center_can_resume_without_finishing_a_queued_stop():
    control = ready()
    for i in range(1, 11):
        step(control, (.5, 0.), i * .05)
    step(control, (0., 0.), .55)
    assert control.stopping_since is not None
    output = step(control, (0., -.5), .60)
    assert control.stopping_since is None
    assert control.transition_neutral_since is None
    assert output != encode()


@pytest.mark.parametrize('old,new', [(a, b) for a in DIRECTIONS for b in DIRECTIONS
                                   if any(x * y < 0 for x, y in zip(a, b))])
def test_each_polarity_reversal_requires_neutral_ack_and_dwell(old, new):
    control = ready()
    for i in range(1, 11):
        step(control, old, i * .05)
    neutral_time = None
    saw_reversed_output = False
    for i in range(11, 38):
        now = i * .05
        output = step(control, new, now)
        if output == encode() and neutral_time is None:
            neutral_time = now
        reversed_output = any((v - NEUTRAL) * request > 0 and original * request < 0
                              for v, request, original in
                              zip(values(output), (new[1], new[0]), (old[1], old[0])))
        if reversed_output:
            assert neutral_time is not None
            assert now - neutral_time >= .1 - 1e-9
            saw_reversed_output = True
    assert saw_reversed_output and control.armed and control.fault is None


def test_reversal_cannot_pass_without_a_new_neutral_reply():
    control = ready()
    for i in range(1, 11):
        step(control, (.5, 0.), i * .05)
    for i in range(11, 18):
        now = i * .05
        output = step(control, (-.5, 0.), now, feedback=False)
        control.sent(output, now)
        if output != encode():
            control.feedback(output[:4] + bytes((0, 0, 0, 1)), now + .001)
    assert output == encode()
    assert control.transition_neutral_since is not None
    assert not control.neutral_ack


@pytest.mark.parametrize('cause', ['release', 'fault', 'stale'])
def test_combined_pending_motion_cannot_survive_disable_or_fault(cause):
    control = ready()
    for i in range(1, 11):
        step(control, (.25, -.25), i * .05)
    step(control, (-.25, .25), .55)
    if cause == 'release':
        control.stop_immediately(.56)
    elif cause == 'fault':
        control.fail('Test bus fault')
    else:
        ack(control, encode(), .86)
        assert control.tick(.87) == encode()
    for i in range(18, 24):
        assert step(control, (-.25, .25), i * .05) == encode()
    assert not control.armed
    assert not control.vector_reversal


def test_host_clamps_oversized_external_mixed_requests_too():
    control = ready()
    control.command(100., (), .05, angular=-100.)
    assert (control.input, control.angular) == (.25, -.25)


@pytest.mark.parametrize('changes', [dict(allow_diagonal='yes'),
                                   dict(automatic_direction_change=False)])
def test_invalid_diagonal_profile_fails_closed(changes):
    with pytest.raises(ValueError):
        profile(**changes)


def test_diagonal_stick_requires_explicit_flexible_mode():
    with pytest.raises(ValueError):
        JoystickConfig(allow_diagonal=True)
