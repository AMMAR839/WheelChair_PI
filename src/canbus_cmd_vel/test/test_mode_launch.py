"""Construct preview and single-writer launches without starting any process."""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext
from canbus_cmd_vel import can_setup


def test_mode_launch_defaults_to_no_can_and_no_autonomous_forwarding(monkeypatch):
    root = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('modes_launch_test', root/'launch/joystick_modes.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(with_can='false', enable_motion='false',
        allow_autonomy='false', can_interface='can0', device_id='0',
        auto_button='3', manual_button='2',
        config_file=str(root/'config/joystick_shanwan.yaml'))
    prepared, workers = [], []
    monkeypatch.setattr(can_setup, 'prepare_can', prepared.append)
    def worker(**kw):
        workers.append(kw)
        from launch_ros.actions import Node
        return Node(**kw)
    monkeypatch.setattr(module, 'Node', worker)
    assert len(module.start_nodes(context)) == 4
    assert not prepared and len(workers) == 2
    assert workers[1]['parameters'][0]['allow_autonomy'] is False
    assert workers[1]['parameters'][0]['cancel_navigation'] is False
    assert workers[1]['parameters'][0]['request_topic'] == '/joystick_modes_preview/autonomy_requested'
    assert workers[1]['parameters'][0]['auto_ready_topic'] == '/joystick_modes_preview/ready'
    workers.clear()
    context.launch_configurations.update(with_can='true', enable_motion='true')
    assert len(module.start_nodes(context)) == 6
    assert prepared == ['can0'] and len(workers) == 3
    selected, bridge = workers[1]['parameters'][0], workers[2]['parameters'][0]
    assert selected['cmd_vel_topic'] == bridge['cmd_vel_topic'] == '/cmd_vel_selected'
    assert selected['enable_topic'] == bridge['joystick_enable_topic']
    assert selected['cancel_navigation'] is True
    assert bridge['require_joystick_enable'] and bridge['enable_motion']
