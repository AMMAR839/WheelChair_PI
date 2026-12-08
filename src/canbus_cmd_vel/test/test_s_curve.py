"""Verify smoothing dynamics and safety interlocks without opening CAN."""

from dataclasses import replace
import random

import pytest

from canbus_cmd_vel.manual_control import Config, ManualControl, NEUTRAL, encode
from canbus_cmd_vel.s_curve import SCurveRamp


def ready(diagonal=True):
    config = Config(enable_motion=True, allow_diagonal=diagonal,
                    automatic_direction_change=True, soft_stop_seconds=.2,
                    neutral_dwell_seconds=.1, slew_codes_per_second=2048.,
                    forward_limit=0x0B00, reverse_limit=0x0500,
                    left_limit=0x0B00, right_limit=0x0500,
                    ramp_profile='s_curve', ramp_time_constant=.025)
    control = ManualControl(config, 0.)
    control.command(0., (), 0.)
    ack(control, encode(), 0.)
    return control


def ack(control, payload, now):
    control.sent(payload, now)
    assert control.feedback(payload[:4] + bytes((0, 0, 0, 1)), now + .001)


def step(control, now, linear=.5, angular=0., feedback=True):
    control.command(linear, (), now, angular=angular)
    payload = control.tick(now)
    if feedback:
        ack(control, payload, now)
    return payload


@pytest.mark.parametrize('target', [0x0500, 0x0B00])
def test_step_response_eases_in_and_out_without_overshoot(target):
    ramp = SCurveRamp(NEUTRAL, 2048., .025)
    previous = NEUTRAL
    increments = []
    for i in range(1, 101):
        value = ramp.step(target, .02)
        assert min(NEUTRAL, target) <= value <= max(NEUTRAL, target)
        assert (value - previous) * (target - NEUTRAL) >= 0
        increments.append(abs(value - previous))
        previous = value
    assert increments[0] < increments[1] < max(increments)
    assert max(increments) <= 2048 * .02 + 1e-7
    assert 0 < increments[19] < max(increments)
    assert previous == target


def test_exact_updates_do_not_depend_on_timestep_partition():
    coarse = SCurveRamp(NEUTRAL, 2048., .025)
    fine = SCurveRamp(NEUTRAL, 2048., .025)
    for _ in range(4):
        coarse.step(0x0B00, .1)
    for _ in range(400):
        fine.step(0x0B00, .001)
    assert coarse.output == pytest.approx(fine.output, abs=1e-8)


def test_changing_targets_stays_bounded_and_respects_slew():
    rng = random.Random(17)
    ramp = SCurveRamp(NEUTRAL, 2048., .025)
    previous = ramp.output
    for _ in range(1500):
        dt = rng.uniform(.005, .1)
        value = ramp.step(rng.randint(0x0500, 0x0B00), dt)
        assert 0x0500 <= value <= 0x0B00
        # Rounding/tail completion can add at most a quarter-count.
        assert abs(value - previous) <= 2048 * dt + .25 + 1e-7
        previous = value
    for _ in range(100):
        ramp.step(0x0A00, .02)
    assert ramp.output == 0x0A00  # New input never indefinitely restarts the ramp.


@pytest.mark.parametrize('diagonal', [False, True])
def test_starts_on_first_tick_and_reaches_forward_threshold_within_240ms(diagonal):
    control = ready(diagonal)
    outputs = [int.from_bytes(step(control, i * .02)[2:4], 'little')
               for i in range(1, 51)]
    assert NEUTRAL < outputs[0] < NEUTRAL + 41
    assert outputs[11] >= 0x0980
    assert outputs[29] == 0x0B00
    assert control.fault is None


def test_axis_change_blends_immediately_without_full_neutral_dwell():
    control = ready()
    for i in range(1, 51):
        step(control, i * .02)
    payload = step(control, 1.02, 0., -.5)
    assert int.from_bytes(payload[:2], 'little') < NEUTRAL
    assert int.from_bytes(payload[2:4], 'little') > NEUTRAL
    assert control.stopping_since is None and control.transition_neutral_since is None


@pytest.mark.parametrize('diagonal', [False, True])
def test_reversal_needs_complete_neutral_ack_and_dwell(diagonal):
    control = ready(diagonal)
    for i in range(1, 51):
        step(control, i * .02)
    neutral_at = reversed_at = None
    for i in range(51, 151):
        now = i * .02
        payload = step(control, now, -.5)
        if payload == encode() and neutral_at is None:
            neutral_at = now
        if int.from_bytes(payload[2:4], 'little') < NEUTRAL and reversed_at is None:
            reversed_at = now
    assert neutral_at is not None and reversed_at - neutral_at >= .1 - 1e-8
    assert reversed_at is not None and control.fault is None


def test_normal_center_stop_is_smooth_and_finishes_without_stored_motion():
    control = ready()
    for i in range(1, 51):
        step(control, i * .02)
    previous = control.output_b
    for i in range(51, 101):
        step(control, i * .02, 0.)
        assert NEUTRAL <= control.output_b <= previous
        assert previous - control.output_b <= 2048 * .02 + .25 + 1e-8
        previous = control.output_b
    assert previous == NEUTRAL
    assert all(r.output == r.first == r.driver == NEUTRAL for r in control.ramps)


def test_reversal_stays_neutral_without_a_new_matching_reply():
    control = ready()
    for i in range(1, 51):
        step(control, i * .02)
    for i in range(51, 91):
        now = i * .02
        payload = step(control, now, -.5, feedback=False)
        if payload != encode():
            ack(control, payload, now)
    assert payload == encode() and not control.neutral_ack
    assert control.transition_neutral_since is not None


@pytest.mark.parametrize('reason', ['release', 'fault', 'stale', 'disabled'])
def test_hard_stop_erases_all_filter_state_and_pending_demand(reason):
    control = ready()
    for i in range(1, 21):
        step(control, i * .02, .25, -.25)
    if reason == 'release':
        control.stop_immediately(.41)
    elif reason == 'fault':
        control.fail('Test CAN error')
    elif reason == 'disabled':
        control.config = replace(control.config, enable_motion=False)
    else:
        ack(control, encode(), .71)
        assert control.tick(.72) == encode()
    assert control.tick(.73) == encode()
    assert all(r.output == r.first == r.driver == NEUTRAL for r in control.ramps)
    if reason != 'disabled':
        assert step(control, .74) == encode()


@pytest.mark.parametrize('changes', [dict(ramp_profile='unknown'),
                                    dict(ramp_time_constant=0.),
                                    dict(ramp_time_constant=float('nan'))])
def test_invalid_smoothing_config_rejected(changes):
    with pytest.raises(ValueError):
        Config(**changes)
