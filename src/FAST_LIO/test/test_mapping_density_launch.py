"""Resolve real launch parameters without starting ROS or hardware nodes."""
import importlib.util
from pathlib import Path

import pytest
import yaml
import launch
from launch.actions import OpaqueFunction
from launch.utilities import visit_all_entities_and_collect_futures


def resolve(path, overrides):
    spec=importlib.util.spec_from_file_location('density_launch',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    nodes=[]
    def node(**kwargs):
        nodes.append(kwargs)
        return OpaqueFunction(function=lambda context:[])
    module.Node=node
    context=launch.LaunchContext();context.launch_configurations.update(overrides)
    visit_all_entities_and_collect_futures(module.generate_launch_description(),context)
    fast=next(n for n in nodes if n['package']=='fast_lio')
    values={}
    for source in fast['parameters']:
        if isinstance(source,dict):
            values.update({k:v.evaluate(context) if hasattr(v,'evaluate') else v
                           for k,v in source.items()})
        else:
            filename=source.perform(context)
            values.update(yaml.safe_load(Path(filename).read_text())['/**']['ros__parameters'])
    return values


@pytest.mark.parametrize('overrides,expected',[
    ({},1),({'static_map':'false'},3),({'static_map':'True'},1),
    ({'point_filter_num':'2'},2)])
def test_static_mapping_keeps_full_density_and_explicit_override(overrides,expected):
    path=Path(__file__).resolve().parents[1]/'launch/mapping_mid360.launch.py'
    assert resolve(path,overrides)['point_filter_num']==expected


def test_localization_keeps_existing_sampling_and_disables_map_writes():
    path=Path(__file__).resolve().parents[2]/'FAST_LIO_LOCALIZATION/launch/localization_mid360.launch.py'
    values=resolve(path,{'map':'/synthetic/prebuilt.pcd'})
    assert values['point_filter_num']==3
    assert values['pcd_save.pcd_save_en'] is False
