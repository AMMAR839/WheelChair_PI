"""Exercise launch construction only; no process or CAN frame is started."""

import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext
from canbus_cmd_vel import can_setup


@pytest.fixture
def launch_code(monkeypatch):
    path = Path(__file__).resolve().parents[1] / 'launch/joystick_manual.launch.py'
    spec = importlib.util.spec_from_file_location('joystick_launch_setup_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    values = context.launch_configurations
    values.update(with_can='false', enable_motion='false', config_file='/unused.yaml',
                  device_id='0', can_interface='can0')
    calls = []
    monkeypatch.setattr(can_setup, 'prepare_can', lambda name: calls.append(name))
    return module, values, calls, context


def test_preview_never_prepares_can(launch_code):
    module, values, calls, context = launch_code
    assert len(module.start_nodes(context)) == 4  # Two workers and their exit handlers.
    assert calls == []


def test_can_is_prepared_before_building_the_controller_launch(launch_code):
    module, values, calls, context = launch_code
    values.update(with_can='true', enable_motion='true')
    assert len(module.start_nodes(context)) == 6
    assert calls == ['can0']


def test_failed_setup_prevents_all_worker_launches(launch_code, monkeypatch):
    module, values, calls, context = launch_code
    values.update(with_can='true', enable_motion='true')
    def fail(name):
        raise RuntimeError('Test setup failure')
    monkeypatch.setattr(can_setup, 'prepare_can', fail)
    monkeypatch.setattr(module, 'Node', lambda **kw: pytest.fail('No worker may be created'))
    with pytest.raises(RuntimeError, match='Test setup failure'):
        module.start_nodes(context)
