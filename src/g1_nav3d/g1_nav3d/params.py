"""读 packages 里的 YAML 配置(机器模型 + 代价 + 节点参数), 线上线下共用一份。"""
from __future__ import annotations

import os
import yaml

from .planner3d import CostModel, RobotModel

DEFAULT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                       'config', 'nav3d_g1.yaml')
if not os.path.isfile(DEFAULT):
    from ament_index_python.packages import get_package_share_directory
    DEFAULT=os.path.join(get_package_share_directory('g1_nav3d'),'config','nav3d_g1.yaml')


def load_config(path=None):
    cfg = yaml.safe_load(open(path or DEFAULT))
    r = dict(cfg.get('robot', {}))
    if 'body_segments' in r:
        r['body_segments'] = tuple(tuple(float(v) for v in seg) for seg in r['body_segments'])
    robot = RobotModel(**r)
    cost = CostModel(**cfg.get('cost', {}))
    cfg['robot_model'] = robot
    cfg['cost_model'] = cost
    return cfg
