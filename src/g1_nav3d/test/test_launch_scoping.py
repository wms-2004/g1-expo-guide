"""The PCD/localization include must not overwrite navigation's map or RViz."""
import importlib.util
from pathlib import Path

import pytest

launch = pytest.importorskip('launch')
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.utilities import visit_all_entities_and_collect_futures


def test_localization_and_navigation_arguments_are_independent(monkeypatch):
    path = Path(__file__).resolve().parents[1]/'launch'/'navigation_ui.launch.py'
    spec = importlib.util.spec_from_file_location('navigation_ui_under_test',path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    captured = {}

    def source(path):
        if 'bridge.launch' in path:
            def bridge(context):
                captured['bridge']=(context.launch_configurations['input_topic'],
                                    context.launch_configurations['auto_enable_motion'],
                                    context.launch_configurations['prepare_walkrun_on_enable'],
                                    context.launch_configurations['yaw_sign'])
            return launch.LaunchDescriptionSource(launch.LaunchDescription([
                DeclareLaunchArgument('input_topic'),DeclareLaunchArgument('auto_enable_motion'),
                DeclareLaunchArgument('prepare_walkrun_on_enable'),DeclareLaunchArgument('yaw_sign'),
                OpaqueFunction(function=bridge)
            ]),location=path)
        child = 'localization' if 'localization_mid360' in path else 'navigation'

        def record(context):
            captured[child] = (context.launch_configurations['map'],
                               context.launch_configurations['rviz'])

        return launch.LaunchDescriptionSource(launch.LaunchDescription([
            DeclareLaunchArgument('map'), DeclareLaunchArgument('rviz',default_value='true'),
            OpaqueFunction(function=record),
        ]),location=path)

    monkeypatch.setattr(module,'get_package_share_directory',lambda name:'/unused/'+name)
    monkeypatch.setattr(module,'PythonLaunchDescriptionSource',source)
    context = launch.LaunchContext()
    context.launch_configurations.update(map='/maps/terrain.yaml',pcd='/maps/raw.pcd',rviz='true',yaw_sign='-1.0')
    visit_all_entities_and_collect_futures(module.generate_launch_description(),context)
    assert captured == {'localization':('/maps/raw.pcd','false'),
                        'bridge':('/cmd_vel_preview','true','false','-1.0'),
                        'navigation':('/maps/terrain.yaml','true')}
    assert context.launch_configurations['map']=='/maps/terrain.yaml'
    assert context.launch_configurations['rviz']=='true'
