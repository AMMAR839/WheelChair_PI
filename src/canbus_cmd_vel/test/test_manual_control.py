"""Behavioral checks without a CAN adapter or wheelchair."""

from canbus_cmd_vel.manual_control import (
    Config, encode, KeyDemand, ManualControl, NEUTRAL,
)
import pytest


def reply(payload, status=0, result_a=0, result_b=0):
    """Make firmware-v1 register readback."""
    return payload[:4] + bytes((status, result_a, result_b, 1))


def ready(enabled=True):
    """Explicit zero plus neutral readback allows subsequent input."""
    control = ManualControl(Config(enable_motion=enabled), 0.0)
    control.command(0.0, (), 0.0)
    control.sent(encode(), 0.0)
    assert control.feedback(reply(encode()), 0.01)
    return control


def run(control, linear, times):
    """Simulate timely commands and register readbacks."""
    outputs = []
    for now in times:
        control.command(linear, (), now)
        payload = control.tick(now)
        outputs.append(int.from_bytes(payload[2:4], 'little'))
        assert payload[:2] == bytes.fromhex('ff07')
        control.sent(payload, now)
        assert control.feedback(reply(payload), now + 0.001)
    return outputs


def test_default_motion_disabled_even_with_healthy_input():
    assert run(ready(False), 0.5, [i / 10 for i in range(1, 11)]) == [NEUTRAL] * 10


@pytest.mark.parametrize('parameters', [
    {'forward_start': 0x0BC0, 'forward_limit': 0x0BC0},
    {'reverse_start': 0x0440, 'reverse_limit': 0x0440},
    {'left_start': 0x0B40, 'left_limit': 0x0B40},
    {'right_start': 0x04C0, 'right_limit': 0x04C0},
])
def test_new_endpoints_require_explicit_experimental_limits(parameters):
    with pytest.raises(ValueError):
        Config(**parameters)
    cfg = Config(experimental_limits=True, **parameters)
    assert not cfg.enable_motion


@pytest.mark.parametrize('parameters', [
    {'forward_limit': 0x0BC1}, {'reverse_limit': 0x043F},
    {'left_limit': 0x0B41}, {'right_limit': 0x04BF},
])
def test_experimental_limits_still_reject_larger_values(parameters):
    with pytest.raises(ValueError):
        Config(experimental_limits=True, **parameters)


@pytest.mark.parametrize('linear,endpoint', [(0.5, 0x0980), (-0.5, 0x0600)])
def test_physical_direction_mapping_and_slew_bound(linear, endpoint):
    values = run(ready(), linear, [i / 10 for i in range(1, 11)])
    assert values[-1] == endpoint
    assert all(abs(b - a) <= 103 for a, b in zip([NEUTRAL] + values, values))
    assert all(min(NEUTRAL, endpoint) <= v <= max(NEUTRAL, endpoint) for v in values)


def test_stop_bypasses_ramp_and_requires_new_neutral_ack():
    control = ready()
    run(control, 0.5, [0.1, 0.2])
    control.command(0.0, (), 0.21)
    assert control.tick(0.22) == encode()
    assert not control.neutral_ack
    control.command(-0.5, (), 0.23)
    assert control.tick(0.24) == encode()


def test_reversal_requires_zero_and_neutral_confirmation():
    control = ready()
    run(control, 0.5, [0.1, 0.2])
    control.command(-0.5, (), 0.21)
    assert control.tick(0.22) == encode()
    assert not control.armed
    control.sent(encode(), 0.23)
    control.feedback(reply(encode()), 0.24)
    control.command(-0.5, (), 0.25)
    assert control.tick(0.26) == encode()  # ACK alone cannot re-arm.
    control.command(0.0, (), 0.27)
    control.command(-0.5, (), 0.28)
    assert int.from_bytes(control.tick(0.29)[2:4], 'little') < NEUTRAL


def test_old_input_cannot_be_resumed_without_zero():
    control = ready()
    run(control, 0.5, [0.1])
    control.sent(encode(), 0.38)
    control.feedback(reply(encode()), 0.39)
    assert control.tick(0.41) == encode()  # Input older than 300 ms.
    control.sent(encode(), 0.42)
    control.feedback(reply(encode()), 0.43)
    control.command(0.5, (), 0.44)
    assert control.tick(0.45) == encode()
    assert not control.armed


def test_no_zero_at_start_never_moves():
    control = ManualControl(Config(enable_motion=True), 0)
    control.sent(encode(), 0)
    control.feedback(reply(encode()), 0.01)
    control.command(0.5, (), 0.02)
    assert control.tick(0.03) == encode()


def test_late_first_tick_waits_for_neutral_readback():
    control = ManualControl(Config(enable_motion=True), 0.0)
    control.command(0.5, (), 0.61)
    payload = control.tick(0.62)
    assert payload == encode()
    assert not control.fault
    control.sent(payload, 0.62)
    assert control.feedback(reply(payload), 0.63)
    assert control.tick(0.64) == encode()  # Fresh readback alone does not arm control.
    control.command(0.0, (), 0.65)
    control.command(0.5, (), 0.66)
    assert control.tick(0.67) != encode()


def test_startup_without_feedback_expires_from_first_send():
    control = ManualControl(Config(enable_motion=True), 0.0)
    assert control.tick(0.62) == encode()
    control.sent(encode(), 0.62)
    assert control.tick(0.95) == encode()
    assert not control.fault
    control.sent(encode(), 0.95)
    assert control.tick(0.98) == encode()
    assert control.fault == 'No matching healthy CAN readback within timeout'


def test_missing_feedback_latches_and_does_not_auto_resume():
    control = ready()
    run(control, 0.5, [0.1])
    control.command(0.5, (), 0.46)
    assert control.tick(0.46) == encode()
    assert control.fault
    control.sent(encode(), 0.47)
    control.feedback(reply(encode()), 0.48)
    control.command(0.0, (), 0.49)
    control.command(0.5, (), 0.50)
    assert control.tick(0.51) == encode()


@pytest.mark.parametrize('data', [
    bytes.fromhex('ff07ff0708000001'),
    bytes.fromhex('ff07ff0700010001'),
    bytes.fromhex('ff07ff0700000101'),
    bytes.fromhex('ff07ff0700000000'),
    bytes.fromhex('ff07ff07000000'),
])
def test_dac_fault_and_old_firmware_fail_closed(data):
    control = ready()
    assert not control.feedback(data, 0.05)
    assert control.fault
    assert control.tick(0.06) == encode()


def test_timeout_status_and_unmatched_readback_do_not_refresh_watchdog():
    control = ready()
    last = control.last_match
    assert not control.feedback(reply(encode(), status=0xFF), 0.1)
    assert not control.feedback(reply(encode(b=0x0500)), 0.1)
    assert not control.feedback(reply(encode()), 0.4)  # Old send record.
    assert control.last_match == last


def test_delayed_readback_cannot_extend_old_send_freshness():
    control = ready()
    assert control.feedback(reply(encode()), 0.3)
    assert control.last_match == 0.0
    control.command(0.5, (), 0.36)
    assert control.tick(0.36) == encode()
    assert control.fault


def test_steering_or_other_axes_requests_neutral_until_zero():
    control = ready()
    run(control, 0.5, [0.1])
    control.command(0.5, (0.0, 1.0), 0.11)
    assert control.tick(0.12) == encode()
    assert not control.armed


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf')])
def test_invalid_input_latches_neutral(value):
    control = ready()
    control.command(value, (), 0.1)
    assert control.tick(0.11) == encode()
    assert control.fault


def test_proportional_mapping_is_bounded_when_endpoints_are_configured():
    control = ManualControl(Config(forward_limit=0x0A00, reverse_start=0x0580,
                                   reverse_limit=0x0500), 0)
    for demand, expected in [(0.25, 0x09C0), (10, 0x0A00),
                             (-0.25, 0x0540), (-10, 0x0500), (0, NEUTRAL)]:
        control.input = demand
        assert control.target_b() == expected


@pytest.mark.parametrize('kwargs', [
    {'forward_limit': 0x0FFF}, {'reverse_limit': 0x00FF},
    {'input_full_scale': float('nan')}, {'command_timeout': 2.0},
    {'reply_timeout': 0.8}, {'slew_codes_per_second': 10000},
])
def test_invalid_configuration_rejected(kwargs):
    with pytest.raises(ValueError):
        Config(**kwargs)


def test_key_source_expires_even_while_ros_publishes_repeatedly():
    keys = KeyDemand()
    assert keys.value(0) == 0
    keys.press('i', 0.1)
    assert keys.value(0.2) == 0.5
    assert keys.value(0.36) == 0
    keys.press(',', 0.4)
    assert keys.value(0.41) == -0.5
    keys.press('k', 0.42)
    assert keys.value(0.43) == 0
    keys.press('j', 0.44)
    assert keys.axes(0.45) == (0.0, 0.5)
    keys.press('l', 0.46)
    assert keys.axes(0.47) == (0.0, -0.5)
    assert keys.axes(0.8) == (0.0, 0.0)


@pytest.mark.parametrize('angular,endpoint', [(0.5, 0x0A00), (-0.5, 0x0600)])
def test_steering_maps_observed_direction_with_b_neutral(angular, endpoint):
    control = ready()
    values = []
    for now in [i / 10 for i in range(1, 11)]:
        control.command(0.0, (), now, angular=angular)
        payload = control.tick(now)
        assert payload[2:4] == bytes.fromhex('ff07')
        values.append(int.from_bytes(payload[:2], 'little'))
        control.sent(payload, now)
        assert control.feedback(reply(payload), now + 0.001)
    assert values[-1] == endpoint
    assert all(abs(b-a) <= 103 for a, b in zip([NEUTRAL]+values, values))
    control.command(0.0, (), 1.01)
    assert control.tick(1.02) == encode()


def test_linear_to_steering_requires_zero_and_new_neutral_confirmation():
    control = ready()
    run(control, 0.5, [0.1, 0.2])
    control.command(0.0, (), 0.21, angular=0.5)
    assert control.tick(0.22) == encode()
    assert not control.armed
    control.sent(encode(), 0.23)
    assert control.feedback(reply(encode()), 0.24)
    control.command(0.0, (), 0.25, angular=0.5)
    assert control.tick(0.26) == encode()
    control.command(0.0, (), 0.27)
    control.command(0.0, (), 0.28, angular=0.5)
    assert int.from_bytes(control.tick(0.29)[:2], 'little') > NEUTRAL


def test_disabled_steering_and_mixed_axes_require_neutral():
    control = ready()
    control.command(0.5, (), 0.1, angular=0.5)
    assert control.tick(0.11) == encode()
    assert not control.armed
    control = ManualControl(Config(enable_motion=True, enable_steering=False), 0)
    control.command(0.0, (), 0.01, angular=0.5)
    assert control.tick(0.02) == encode()
    assert not control.armed


def test_tiny_angular_noise_does_not_turn_a_linear_command_into_steering():
    control = ready()
    control.command(0.5, (), 0.1, angular=1e-10)
    payload = control.tick(0.1)
    assert int.from_bytes(payload[:2], 'little') == NEUTRAL
    assert int.from_bytes(payload[2:4], 'little') > NEUTRAL


def test_lost_steering_input_and_reply_both_stop_a_and_b():
    for expiry in ('input', 'reply'):
        control = ready()
        control.command(0.0, (), 0.1, angular=0.5)
        payload = control.tick(0.1)
        control.sent(payload, 0.1)
        control.feedback(reply(payload), 0.101)
        if expiry == 'input':
            control.sent(payload, 0.35)
            control.feedback(reply(payload), 0.36)
        else:
            control.command(0.0, (), 0.46, angular=0.5)
        assert control.tick(0.46) == encode()
        assert not control.armed


@pytest.mark.parametrize('kwargs', [
    {'left_start': 0x0980}, {'left_limit': 0x0B80},
    {'right_start': 0x0680}, {'right_limit': 0x0480},
    {'turn_full_scale': float('nan')},
])
def test_invalid_steering_configuration_rejected(kwargs):
    with pytest.raises(ValueError):
        Config(**kwargs)


@pytest.mark.parametrize('linear,angular,a,b', [
    (0.5, 0.0, NEUTRAL, 0x0B80), (-0.5, 0.0, NEUTRAL, 0x0480),
    (0.0, 0.5, 0x0B00, NEUTRAL), (0.0, -0.5, 0x0500, NEUTRAL),
])
def test_fastest_observed_profile_ramps_and_stops(linear, angular, a, b):
    from pathlib import Path

    import yaml

    profile = Path(__file__).resolve().parents[1] / 'config/keyboard_observed_fast.yaml'
    params = yaml.safe_load(profile.read_text())['canbus_cmd_vel']['ros__parameters']
    assert params['enable_motion'] is False
    params['enable_motion'] = True
    control = ManualControl(Config(**params), 0.0)
    control.command(0.0, (), 0.0)
    control.sent(encode(), 0.0)
    assert control.feedback(reply(encode()), 0.001)
    previous = (NEUTRAL, NEUTRAL)
    for index in range(1, 16):
        now = index / 10
        control.command(linear, (), now, angular=angular)
        payload = control.tick(now)
        current = (int.from_bytes(payload[:2], 'little'),
                   int.from_bytes(payload[2:4], 'little'))
        assert all(abs(x - y) <= 103 for x, y in zip(previous, current))
        assert current[0] == NEUTRAL or current[1] == NEUTRAL
        control.sent(payload, now)
        assert control.feedback(reply(payload), now + 0.001)
        previous = current
    assert current == (a, b)
    control.command(0.0, (), 1.51)
    assert control.tick(1.52) == encode()


@pytest.mark.parametrize('kwargs', [
    {'forward_limit': 0x0C00}, {'reverse_limit': 0x0400},
    {'left_limit': 0x0B80}, {'right_limit': 0x0480},
])
def test_endpoints_beyond_observations_remain_rejected(kwargs):
    with pytest.raises(ValueError):
        Config(**kwargs)
def test_can_error_decoder_identifies_jetson_tx_warning_and_passive():
    from canbus_cmd_vel.manual_control import describe_can_error
    warning = describe_can_error(4, bytes.fromhex('0008000000006001'))
    passive = describe_can_error(4, bytes.fromhex('0020000000008001'))
    assert 'TX_WARNING' in warning and 'TX=96 RX=1' in warning
    assert 'TX_PASSIVE' in passive and 'TX=128 RX=1' in passive
    assert 'NO_ACK' in describe_can_error(0x20, bytes(8))
    assert 'BUS_OFF' in describe_can_error(0x40, b'')
