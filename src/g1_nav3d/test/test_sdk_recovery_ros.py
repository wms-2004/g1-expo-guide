"""Actual bridge worker with test-only fake SDK: no Unitree library/hardware.

Faults enter through SetVelocity; production callbacks, policy, worker, ROS
transport, planner, controller and mission manager all execute unchanged.
"""
import os
from pathlib import Path
import subprocess
import time

import pytest
from test_continuous_route_ros import MissionHarness

ROOT=Path(__file__).resolve().parents[3]
BINARY=ROOT/'build/g1_velocity_bridge/nav_velocity_bridge_fault_test'
pytestmark=pytest.mark.skipif(not (
    os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232
    and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    and BINARY.is_file()),reason='Requires isolated localhost DDS and compiled fake SDK target')


@pytest.mark.parametrize('scenario',['recover','persistent','reject','cancel'])
def test_bridge_actual_worker_timeout_recovery_and_failure(tmp_path,monkeypatch,scenario):
    from rclpy.qos import DurabilityPolicy,QoSProfile
    from std_msgs.msg import Bool
    h=MissionHarness(tmp_path,monkeypatch,align_heading=True)
    log=(tmp_path/'bridge.log').open('w')
    process=None
    try:
        linked=subprocess.run(['ldd',str(BINARY)],capture_output=True,text=True,check=True).stdout
        assert 'unitree' not in linked and 'libddsc.so' not in linked and 'libddscxx' not in linked
        # This target has no Unitree symbols/libraries or hardware transport.
        process=subprocess.Popen([str(BINARY),'--ros-args','-p','dry_run:=false',
            '-p','auto_enable_motion:=true','-p','prepare_walkrun_on_enable:=false',
            '-p','trial_seconds:=0.0','-p','travel_limit:=0.0','-p','turn_limit:=0.0'],
            env=dict(os.environ,G1_FAKE_SDK_SCENARIO='recover' if scenario=='cancel' else scenario),
            stdout=log,stderr=subprocess.STDOUT)
        statuses=[];hardware=[]
        h.io.create_subscription(h.String,'/nav/bridge_status',
            lambda m:statuses.append((time.monotonic(),m.data.split()[1])),
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        h.io.create_subscription(h.Twist,'/nav/hardware_cmd_vel',
            lambda m:hardware.append((time.monotonic(),m.linear.x,m.angular.z)),10)
        healthy=h.io.create_publisher(Bool,'/nav/healthy',10)
        relay=h.io.create_publisher(h.Twist,'/cmd_vel_preview',10)
        h.io.create_subscription(h.Twist,'/nav/cmd_vel_raw',relay.publish,10)
        timer=h.io.create_timer(.05,lambda:healthy.publish(Bool(data=True)))
        h.wait(lambda:statuses and statuses[-1][1]=='waiting_new_goal_and_plan')
        request,_=h.start([[3.05,3.05,0.],[8.05,3.05,0.]],headings=[1.,-1.])
        h.wait(lambda:any(s in ('sdk_timeout_recovering','sdk_error') for _,s in statuses))
        if scenario=='reject':
            h.wait(lambda:not h.manager.queue.active)
            assert h.manager.queue.state=='bridge_disabled'
            assert not any(s=='sdk_timeout_recovered' for _,s in statuses)
        else:
            h.wait(lambda:h.states[-1]=='sdk_timeout_recovering')
            assert h.manager.queue.active and h.manager.queue.index==0
            if scenario=='cancel':
                assert h.action('cancel').success
                after=time.monotonic();h.spin(2.)
                assert not h.manager.queue.active
                assert all(v==w==0. for t,v,w in hardware if t>after+.2)
                # Channel recovery may return to idle; it cannot revive the goal.
                assert not h.manager.queue.active and len(h.missions)==1
            elif scenario=='persistent':
                h.wait(lambda:any(s=='sdk_error' for _,s in statuses),seconds=14.)
                h.wait(lambda:not h.manager.queue.active)
                assert h.manager.queue.state=='bridge_disabled'
                assert not any(s=='sdk_timeout_recovered' for _,s in statuses)
            else:
                h.wait(lambda:any(s=='sdk_timeout_recovered' for _,s in statuses),seconds=8.)
                start=next(t for t,s in statuses if s=='sdk_timeout_recovering')
                end=next(t for t,s in statuses if s=='sdk_timeout_recovered')
                assert end-start>=1.
                stopped=[(v,w) for t,v,w in hardware if start+.15<t<end-.1]
                assert stopped and all(v==w==0. for v,w in stopped)
                h.wait(lambda:any(t>end and (v!=0. or w!=0.) for t,v,w in hardware))
                assert h.manager.queue.active and h.manager.queue.index==0
                assert len(h.missions)==1 and h.controller._goal_request.header.stamp==request.header.stamp
        assert process.poll() is None
        assert len(h.missions)==1
        log.flush();text=(tmp_path/'bridge.log').read_text()
        assert 'SIMULATED SDK FAULT TEST' in text and 'FAKE_SDK_FAULT' in text
    finally:
        if process is not None:
            process.terminate()
            try:process.wait(timeout=5.)
            except subprocess.TimeoutExpired:process.kill();process.wait()
        log.close();h.close()
