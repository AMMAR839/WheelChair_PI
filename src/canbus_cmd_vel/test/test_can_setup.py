"""Test preparation with fake interface/process commands; never opens CAN."""

from types import SimpleNamespace
import subprocess

import pytest

from canbus_cmd_vel import can_setup as setup


def interface(up=False, tx=0, bitrate=250000, state=None):
    return {'flags': ['UP'] if up else [], 'linkinfo': {
        'info_kind': 'can', 'info_data': {'state': state or ('ERROR-ACTIVE' if up else 'STOPPED'),
        'bittiming': {'bitrate': bitrate}, 'berr_counter': {'tx': tx, 'rx': 0}}}}


@pytest.fixture
def commands(monkeypatch):
    monkeypatch.setattr(setup, 'active_controllers', lambda: [])
    monkeypatch.setattr(setup.os, 'geteuid', lambda: 1000)
    calls = []
    monkeypatch.setattr(setup.subprocess, 'run', lambda args, **kw: calls.append(args))
    return calls


def test_clean_down_interface_is_configured_then_verified(commands, monkeypatch):
    states = iter([interface(), interface(up=True)])
    monkeypatch.setattr(setup, 'read_interface', lambda _: next(states))
    setup.prepare_can('can0')
    assert commands == [
        ['sudo', '-v'], ['sudo', '-n', 'ip', 'link', 'set', 'can0', 'type', 'can',
                        'bitrate', '250000', 'loopback', 'off', 'listen-only', 'off',
                        'fd', 'off', 'restart-ms', '0'],
        ['sudo', '-n', 'ip', 'link', 'set', 'can0', 'up']]


def test_healthy_up_interface_needs_no_sudo_or_configuration(commands, monkeypatch):
    monkeypatch.setattr(setup, 'read_interface', lambda _: interface(up=True))
    setup.prepare_can('can0')
    assert commands == []


def test_small_residual_counters_remain_for_neutral_only_bridge_gate(commands, monkeypatch):
    monkeypatch.setattr(setup, 'read_interface', lambda _: interface(up=True, tx=30))
    setup.prepare_can('can0')
    assert commands == []


@pytest.mark.parametrize('state', [interface(tx=30), interface(up=True, tx=96),
                                 interface(up=True, bitrate=500000),
                                 interface(up=True, state='BUS-OFF')])
def test_fault_or_wrong_active_bitrate_is_never_reset(commands, monkeypatch, state):
    monkeypatch.setattr(setup, 'read_interface', lambda _: state)
    with pytest.raises(RuntimeError):
        setup.prepare_can('can0')
    assert commands == []


def test_another_controller_blocks_before_read_or_privilege(commands, monkeypatch):
    monkeypatch.setattr(setup, 'active_controllers', lambda: ['123: canbus_cmd_vel'])
    monkeypatch.setattr(setup, 'read_interface', lambda _: pytest.fail('Must not read/configure CAN'))
    with pytest.raises(RuntimeError, match='Sesi kendali lain'):
        setup.prepare_can('can0')
    assert commands == []


def test_denied_sudo_aborts_without_configuring(commands, monkeypatch):
    monkeypatch.setattr(setup, 'read_interface', lambda _: interface())
    def denied(args, **kwargs):
        commands.append(args)
        raise subprocess.CalledProcessError(1, args)
    monkeypatch.setattr(setup.subprocess, 'run', denied)
    with pytest.raises(subprocess.CalledProcessError):
        setup.prepare_can('can0')
    assert commands == [['sudo', '-v']]


def test_post_configuration_verification_is_required(commands, monkeypatch):
    states = iter([interface(), interface(up=True, state='ERROR-PASSIVE')])
    monkeypatch.setattr(setup, 'read_interface', lambda _: next(states))
    with pytest.raises(RuntimeError):
        setup.prepare_can('can0')


@pytest.mark.parametrize('args,blocked', [
    (['python3', '/opt/ros/humble/bin/ros2', 'launch', 'canbus_cmd_vel', 'imu_mid360.launch.py'], False),
    (['python3', 'scripts/record_joystick_imu.py'], False),
    (['python3', '/opt/ros/humble/bin/ros2', 'launch', 'canbus_cmd_vel', 'joystick_modes.launch.py'], True),
    (['python3', '/opt/ros/humble/bin/ros2', 'run', 'canbus_cmd_vel', 'joystick_modes'], True),
    (['python3', '/ws/install/canbus_cmd_vel/lib/canbus_cmd_vel/joystick_modes'], True),
    (['bash', '-c', 'ros2 launch canbus_cmd_vel joystick_manual.launch.py'], False),
    (['ssh', 'host', 'cansend can0 data'], False),
    (['python3', '/opt/ros/humble/bin/ros2', 'launch', 'canbus_cmd_vel', 'joystick_manual.launch.py'], True),
    (['python3', '/ws/install/canbus_cmd_vel/lib/canbus_cmd_vel/canbus_cmd_vel'], True),
    (['python3', 'scripts/uji_kecepatan_bertahap.py'], True),
    (['python3', '-u', 'scripts/uji_kecepatan_bertahap.py'], True),
    (['python3', '-u', '-B', '/ws/install/canbus_cmd_vel/lib/canbus_cmd_vel/canbus_cmd_vel'], True),
    (['python3', '-c', 'cansend can0 data'], False),
    (['cansend', 'can0', '123#00'], True),
])
def test_controller_detection_uses_executable_tokens(args, blocked):
    assert setup.is_controller(args) is blocked


def test_read_interface_rejects_non_can(monkeypatch):
    monkeypatch.setattr(setup.subprocess, 'run', lambda *a, **kw: SimpleNamespace(
        stdout='[{"linkinfo":{"info_kind":"vcan"}}]'))
    with pytest.raises(RuntimeError, match='bukan interface CAN'):
        setup.read_interface('vcan0')
