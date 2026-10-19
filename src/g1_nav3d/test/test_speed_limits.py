"""Check that all live command stages agree and tracking can attain the cap."""
from pathlib import Path
from types import SimpleNamespace
import sys
import numpy as np
import pytest
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.params import load_config


def test_command_chain_caps_match_and_continuous_budgets_remain_disabled():
    src=Path(__file__).resolve().parents[2]
    cfg=load_config()['controller']
    nav=yaml.safe_load((src/'g1_nav/config/nav2.yaml').read_text())
    bridge=yaml.safe_load((src/'g1_velocity_bridge/config/bridge.yaml').read_text())['nav_velocity_bridge']['ros__parameters']
    gate=nav['velocity_gate']['ros__parameters']
    smoother=nav['velocity_smoother']['ros__parameters']
    assert cfg['max_linear']==gate['max_linear_velocity']==bridge['max_vx']==smoother['max_velocity'][0]==1.
    assert cfg['max_angular']==gate['max_angular_velocity']==bridge['max_wz']==smoother['max_velocity'][2]==.8
    assert cfg['terminal_max_angular']==bridge['terminal_max_wz']==.80
    assert smoother['min_velocity'][2]==-.8
    assert all(bridge[k]==0 for k in ('trial_seconds','travel_limit','turn_limit'))


def test_long_straight_reaches_one_and_terminal_alignment_obeys_angular_cap():
    from g1_nav3d.path_tracking import PathFollower
    f=PathFollower(load_config()['controller'])
    f.goal=np.array([5.,0.,0.]);f.goal_yaw=1.
    f.set_path([[0.,0.,0.],[5.,0.,0.]])
    cmd=f.command(np.zeros(3),0.,np.zeros(3),0.)
    assert cmd.linear==pytest.approx(1.) and cmd.angular==0.
    f.goal=np.zeros(3)
    f.command(np.zeros(3),0.,np.zeros(3),1.)
    cmd=f.command(np.zeros(3),0.,np.zeros(3),1.4)
    assert cmd.linear==0. and cmd.angular==pytest.approx(.80)
