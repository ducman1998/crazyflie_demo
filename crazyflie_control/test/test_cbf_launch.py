"""Check CBF launch argument conversion without starting ROS nodes."""

from pathlib import Path
import runpy

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest

from crazyflie_control import launch_helpers


@pytest.mark.parametrize('target, expected', [
    (None, [2.4, -2.4]),
    ('[1.0, -1.0]', [1.0, -1.0]),
])
def test_cbf_launch_passes_target_array(monkeypatch, target, expected):
    package = Path(__file__).resolve().parents[1]
    monkeypatch.setattr(launch_helpers, 'get_package_share_directory', lambda _: str(package))
    nodes = []

    def capture_node(**kwargs):
        nodes.append(kwargs)
        return OpaqueFunction(function=lambda context: [])

    monkeypatch.setattr(launch_helpers, 'Node', capture_node)
    launch_file = runpy.run_path(str(package / 'launch/cbf_rviz.launch.py'))
    description = launch_file['generate_launch_description']()
    context = LaunchContext()
    if target is not None:
        context.launch_configurations['target_position'] = target
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)

    cbf_node = next(node for node in nodes if node.get('executable') == 'cbf')
    parameters = evaluate_parameters(
        context, normalize_parameters([cbf_node['parameters'][-1]]))[0]
    assert list(parameters['target_position']) == expected
    assert all(isinstance(value, float) for value in parameters['target_position'])
