"""Shortest yaw error, one-time tolerance acceptance and failure bounds."""
from pathlib import Path
import math
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.heading_alignment import HeadingAlignment
from g1_nav3d.path_tracking import wrap


@pytest.mark.parametrize('target,yaw,sign',[(1.,0.,1),(-1.,0.,-1),(-3.,3.,1),(3.,-3.,-1)])
def test_shortest_signed_turn(target,yaw,sign):
    c=HeadingAlignment({})
    command=c.command(target,yaw,0.,0.)
    if abs(wrap(target-yaw))<=c.tolerance:
        assert command is None
    else:
        assert math.copysign(1,command.angular)==sign and command.linear==0.


def test_slowing_near_target_and_accepting_ten_degrees_without_settling():
    c=HeadingAlignment({})
    assert c.command(1.,0.,0.,0.).angular==.8
    slow=c.command(1.,.8,.15,1.)
    assert .25<=slow.angular<.8 and slow.linear==0.
    assert c.command(1.,1.-math.radians(4),.2,2.) is None
    assert c.command(1.,.88,.3,3.1) is None  # body sway never reopens accepted arrival
    c.reset()
    assert c.command(1.,.8,0.,4.).state=='aligning_goal_yaw'


@pytest.mark.parametrize('degrees',[0.,9.,10.])
def test_accepted_arrival_within_ten_degrees_does_not_force_unneeded_turn(degrees):
    c=HeadingAlignment({})
    assert c.command(0.,math.radians(degrees),.3,0.) is None
    assert c.command(0.,math.radians(14),.3,.01) is None


def test_measured_rotation_slows_approach_without_reversing_or_reintroducing_weak_commands():
    resting=HeadingAlignment({}).command(.3,0.,0.,0.)
    turning=HeadingAlignment({}).command(.3,0.,.6,0.)
    assert .25<=turning.angular<resting.angular<=.8
    # A large/noisy rate cannot request reverse motion before reaching tolerance.
    assert HeadingAlignment({}).command(.2,0.,2.,0.).angular==.25
    assert HeadingAlignment({}).command(-.2,0.,-2.,0.).angular==-.25


def simulate_heading(config, degrees, *, delay_seconds=.12, acceleration=.8, weak_below=.18):
    """Synthetic gait lag/weak-response model; this is not robot evidence."""
    controller=HeadingAlignment(config)
    target=math.radians(degrees);yaw=rate=0.;dt=.02
    delay=[0.]*round(delay_seconds/dt);accepted=None;accept_error=None;peak=0.
    for i in range(2000):
        now=i*dt;command=controller.command(target,yaw,rate,now)
        if controller.fault:return dict(accepted=False,fault=controller.fault,seconds=now)
        if command is None and accepted is None:
            accepted=now;accept_error=math.degrees(abs(wrap(target-yaw)))
        requested=0. if command is None else command.angular
        peak=max(peak,abs(requested));delay.append(requested);desired=delay.pop(0)
        if abs(desired)<weak_below:desired=0.
        rate+=float(np.clip(desired-rate,-acceleration*dt,acceleration*dt))
        yaw=wrap(yaw+rate*dt)
        if accepted is not None and now-accepted>=2.:
            return dict(accepted=True,seconds=accepted,accept_error_degrees=accept_error,
                after_stop_error_degrees=math.degrees(abs(wrap(target-yaw))),peak_command=peak)
    return dict(accepted=False,fault='model_timeout')


@pytest.mark.parametrize('degrees',[11.,-12.,30.,-90.,170.])
@pytest.mark.parametrize('delay,acceleration',[(.1,.8),(.2,.6)])
def test_small_and_large_turns_reach_tolerance_with_delayed_weak_gait_response(degrees,delay,acceleration):
    result=simulate_heading({},degrees,delay_seconds=delay,acceleration=acceleration)
    assert result['accepted'],result
    assert result['accept_error_degrees']<=10. and result['after_stop_error_degrees']<=10.,result
    assert result['seconds']<8. and result['peak_command']<=.8,result


def test_stall_and_progressing_but_never_reaching_tolerance_have_bounded_faults():
    c=HeadingAlignment({})
    c.command(1.,0.,0.,0.)
    assert c.command(1.,0.,0.,6.).state=='terminal_turn_unresponsive'
    assert c.command(1.,1.,0.,7.).state=='terminal_turn_unresponsive'
    c.reset()
    c.command(2.,0.,.2,0.)
    for t in range(1,30):
        assert c.command(2.,t*.04,.2,float(t)).state=='aligning_goal_yaw'
    assert c.command(2.,1.2,.2,30.).state=='waypoint_heading_timeout'


def test_sensor_or_obstacle_pause_does_not_count_as_a_turn_failure():
    c=HeadingAlignment({})
    c.command(1.,0.,0.,0.)
    c.pause(1.);c.pause(20.)
    assert c.command(1.,.1,0.,40.).state=='aligning_goal_yaw'
    assert c.fault is None and c.started==39.


@pytest.mark.parametrize('target',[math.pi/2,-math.pi/2,3.1,-3.1])
def test_delayed_inertial_yaw_model_converges_and_holds(target):
    c=HeadingAlignment({});yaw=0.;rate=0.;delay=[0.]*5
    for i in range(1200):
        now=i*.02
        cmd=c.command(target,yaw,rate,now)
        if cmd is None:
            assert abs(wrap(target-yaw))<=math.radians(10)
            return
        assert c.fault is None
        delay.append(cmd.angular);desired=delay.pop(0)
        rate+=np.clip(desired-rate,-.8*.02,.8*.02)
        yaw=wrap(yaw+rate*.02)
    pytest.fail('Heading did not converge in the delayed response model')


@pytest.mark.parametrize('config',[{'waypoint_yaw_tolerance':float('nan')},
                                 {'waypoint_yaw_max_speed':.05},
                                 {'waypoint_yaw_rate_damping':-1.},
                                 {'waypoint_yaw_rate_damping':float('nan')},
                                 {'waypoint_yaw_tolerance':math.pi}])
def test_invalid_parameters_fail_closed(config):
    with pytest.raises(ValueError):HeadingAlignment(config)


def test_mission_reads_all_saved_headings_and_keeps_unspecified_heading_optional():
    from types import SimpleNamespace
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped
    from g1_nav3d.controller_node import Controller3D
    msg=Path();msg.header.frame_id='map';msg.header.stamp.sec=10
    for x in (1.,2.):
        p=PoseStamped();p.pose.position.x=x;msg.poses.append(p)
    msg.poses[0].pose.orientation.w=0.
    msg.poses[1].pose.orientation.z=3.*math.sin(.2)
    msg.poses[1].pose.orientation.w=3.*math.cos(.2)
    accepted=[]
    fake=SimpleNamespace(tp={'map_frame':'map'},waypoint_dwell_seconds=5.,
        follower=SimpleNamespace(set_mode=lambda mode:None),
        on_goal_request=lambda goal:accepted.append(goal) or True)
    Controller3D.on_mission(fake,msg)
    assert len(accepted)==1 and fake._mission_yaws==[None,pytest.approx(.4)]
    before=fake._mission_points.copy()
    msg.poses[0].pose.orientation.w=float('nan')
    Controller3D.on_mission(fake,msg)
    assert len(accepted)==1 and np.array_equal(fake._mission_points,before)
