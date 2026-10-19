#!/usr/bin/env python3
"""All navigation stages in localhost DDS; bridge is forced to dry_run.

Synthetic odometry/cloud/correction replace hardware localization. No Unitree
SDK initialization or commands. Tests the real new map and unified launch.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

os.environ['ROS_DOMAIN_ID']='196'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ['RMW_IMPLEMENTATION']='rmw_fastrtps_cpp'
os.environ['PYTHONNOUSERSITE']='1'
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,TransformStamped,Twist
from nav_msgs.msg import Odometry,Path as NavPath
from sensor_msgs.msg import PointCloud2,PointField
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from scipy.spatial.transform import Rotation
from tf2_ros import StaticTransformBroadcaster
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.voxelmap import VoxelMap


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--map',required=True)
    ap.add_argument('--domain',type=int,default=196)
    ap.add_argument('--auto-heading',action='store_true')
    ap.add_argument('--check-terminal-residue',action='store_true')
    ap.add_argument('--with-audio',action='store_true')
    ap.add_argument('--output-dir',required=True)
    ap.add_argument('--start',nargs=2,type=float)
    ap.add_argument('--goal',nargs=2,type=float)
    ap.add_argument('--expected-max-forward',type=float,default=1.)
    ap.add_argument('--feed-floor-cloud',action='store_true')
    a=ap.parse_args();out=Path(a.output_dir);out.mkdir(parents=True,exist_ok=True)
    os.environ['ROS_DOMAIN_ID']=str(a.domain)
    os.environ['ROS_LOG_DIR']=str(out/'ros_log')
    v=VoxelMap.load(a.map);T=np.array(v.meta.get('level_transform',np.eye(4)))
    from scipy import ndimage
    from g1_nav3d.params import load_config
    from g1_nav3d.planner3d import build_layers,plan_path
    cfg=load_config();layers=build_layers(v,cfg['robot_model'],cfg['cost_model'])
    if a.start is not None and a.goal is not None:
        start=np.r_[a.start,v.ground_height[tuple(v.world_to_idx([*a.start,0])[:2])]]
        end=np.r_[a.goal,v.ground_height[tuple(v.world_to_idx([*a.goal,0])[:2])]]
    else:
        labels,_=ndimage.label(layers.traversable.any(axis=2))
        sizes=np.bincount(labels.ravel());sizes[0]=0
        component=labels==sizes.argmax()
        cells=np.argwhere(component)
        clearance=ndimage.distance_transform_edt(component)
        seed=cells[np.argmax(clearance[tuple(cells.T)])]
        start=np.r_[v.origin[:2]+(seed+.5)*v.res,v.ground_height[tuple(seed)]]
        end=None
        for ij in cells[::max(1,len(cells)//300)]:
            target=np.r_[v.origin[:2]+(ij+.5)*v.res,v.ground_height[tuple(ij)]]
            if not 2.5<=np.linalg.norm(target[:2]-start[:2])<=4.:continue
            candidate,info=plan_path(v,start,target,cfg['robot_model'],cfg['cost_model'],region_margin=(1.,))
            if candidate is not None and info.get('route')=='direct':end=target;break
        assert end is not None,'No verified direct test route on this map'
    position=(start+[0,0,1.3]-T[:3,3])@T[:3,:3]
    yaw=math.atan2(*(end[:2]-start[:2])[::-1])
    body=Rotation.from_matrix(T[:3,:3].T)*Rotation.from_euler('z',yaw)*Rotation.from_euler('x',np.pi)
    rclpy.init();node=rclpy.create_node('unified_navigation_dry_test')
    odom_pub=node.create_publisher(Odometry,'/Odometry',10)
    cloud_pub=node.create_publisher(PointCloud2,'/cloud_registered',10)
    correction_pub=node.create_publisher(Odometry,'/map_to_odom',10)
    goal_pub=node.create_publisher(PoseStamped,'/goal_pose',10)
    waypoint_pub=node.create_publisher(NavPath,'/nav3d/waypoints',10)
    draft_pub=node.create_publisher(String,'/nav3d/waypoint_draft',10)
    stale_pub=node.create_publisher(PoseStamped,'/nav3d/goal_reached',10)
    requests=[];mission_states=[];reached=[];controller_states=[];audio_events=[]
    timeline=[]
    def record(kind, value, destination):
        destination.append(value)
        timeline.append((time.monotonic(),kind,value))
    node.create_subscription(String,'/nav3d/audio/status',
        lambda m:audio_events.append((time.monotonic(),json.loads(m.data))),
        QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String,'/nav3d/controller_status',lambda m:record('controller',m.data,controller_states),10)
    node.create_subscription(PoseStamped,'/goal_pose',requests.append,10)
    node.create_subscription(PoseStamped,'/nav3d/goal_reached',reached.append,10)
    node.create_subscription(String,'/nav3d/waypoint_state',lambda m:record('mission',json.loads(m.data),mission_states),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    velocities=[];plans=[];states=[]
    ii=np.argwhere(np.isfinite(v.ground_height))
    floor=np.c_[v.origin[:2]+(ii+.5)*v.res,v.ground_height[tuple(ii.T)]]
    floor=(floor-T[:3,3])@T[:3,:3]
    floor_bytes=floor.astype(np.float32).tobytes() if a.feed_floor_cloud else b''
    node.create_subscription(Twist,'/nav/hardware_cmd_vel',lambda m:velocities.append(
        (time.monotonic(),m.linear.x,m.angular.z)),10)
    node.create_subscription(NavPath,'/nav3d/plan',lambda m:plans.append(len(m.poses)),10)
    node.create_subscription(String,'/nav/bridge_status',lambda m:record('bridge',m.data,states),
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    bc=StaticTransformBroadcaster(node)
    tr=TransformStamped();tr.header.frame_id='map';tr.child_frame_id='camera_init'
    tr.header.stamp=node.get_clock().now().to_msg();tr.transform.rotation.w=1.;bc.sendTransform(tr)
    fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
    q=body.as_quat()
    def feed():
        stamp=node.get_clock().now().to_msg()
        od=Odometry();od.header.stamp=stamp;od.header.frame_id='camera_init';od.child_frame_id='body'
        p=od.pose.pose.position;p.x,p.y,p.z=map(float,position)
        rot=od.pose.pose.orientation;rot.x,rot.y,rot.z,rot.w=map(float,q)
        odom_pub.publish(od)
        cloud=PointCloud2();cloud.header=od.header;cloud.height=1;cloud.width=len(floor) if a.feed_floor_cloud else 0
        cloud.fields=fields;cloud.point_step=12;cloud.row_step=12*cloud.width;cloud.is_dense=True;cloud.data=floor_bytes
        cloud_pub.publish(cloud)
        corr=Odometry();corr.header.stamp=stamp;corr.header.frame_id='map';corr.child_frame_id='camera_init'
        corr.pose.pose.orientation.w=1.;correction_pub.publish(corr)
    node.create_timer(.05,feed)
    def spin(sec):
        stop=time.monotonic()+sec
        while time.monotonic()<stop:rclpy.spin_once(node,timeout_sec=.02)
    def goal():
        g=PoseStamped();g.header.frame_id='map_level' if 'level_transform' in v.meta else v.frame_id;g.header.stamp=node.get_clock().now().to_msg()
        g.pose.position.x,g.pose.position.y=map(float,end[:2])
        g.pose.orientation.z=math.sin(yaw/2);g.pose.orientation.w=math.cos(yaw/2)
        goal_pub.publish(g)
    mission_file=str(out/'mission.yaml')
    if Path(mission_file).exists():Path(mission_file).unlink()
    log=open(out/'launch.log','w')
    process=subprocess.Popen(['ros2','launch','g1_nav3d','navigation_ui.launch.py',f'map:={a.map}',
        'start_localization:=false','start_lidar_bridge:=false','rviz:=false','dry_run:=true',
        'auto_enable_motion:=true','prepare_walkrun_on_enable:=false',f'mission_file:={mission_file}'],stdout=log,stderr=subprocess.STDOUT,
        start_new_session=True)
    def action(name):
        client=node.create_client(Trigger,'/nav3d/waypoints/'+name)
        assert client.wait_for_service(timeout_sec=4),name
        future=client.call_async(Trigger.Request());deadline=time.monotonic()+5
        while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.02)
        assert future.done(),name
        response=future.result();node.destroy_client(client);return response
    def motion_enable(enabled):
        client=node.create_client(SetBool,'/nav/enable_motion')
        assert client.wait_for_service(timeout_sec=4)
        request=SetBool.Request();request.data=enabled;future=client.call_async(request)
        deadline=time.monotonic()+5
        while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.02)
        assert future.done() and future.result().success
        node.destroy_client(client)
    def move_to(level_position):
        position[:]=(level_position+[0,0,1.3]-T[:3,3])@T[:3,:3]
    def wait_until(predicate, seconds=7):
        stop=time.monotonic()+seconds
        while not predicate() and time.monotonic()<stop:spin(.1)
        assert predicate(),f'Timeout: {mission_states[-1] if mission_states else states[-3:]}'
    try:
        spin(5)
        assert process.poll() is None
        assert velocities and all(v==0 and w==0 for _,v,w in velocities)
        halfway=start+.5*(end-start)
        halfway[2]=v.ground_height[tuple(v.world_to_idx(halfway)[:2])]
        draft=NavPath();draft.header.frame_id='map_level' if 'level_transform' in v.meta else v.frame_id
        draft.header.stamp=node.get_clock().now().to_msg()
        for target in (halfway,end):
            item=PoseStamped();item.header=draft.header
            item.pose.position.x,item.pose.position.y,item.pose.position.z=map(float,target)
            if a.auto_heading:
                item.pose.orientation.w=0.
            else:
                item.pose.orientation.z=math.sin(yaw/2);item.pose.orientation.w=math.cos(yaw/2)
            draft.poses.append(item)
        waypoint_pub.publish(draft);spin(1)
        assert mission_states[-1]['state']=='draft' and len(mission_states[-1]['waypoints'])==2
        if a.with_audio:
            import wave
            from copy import deepcopy
            values=deepcopy(mission_states[-1]['waypoints'])
            for index,duration in enumerate((1.1,.35)):
                filename=out/f'waypoint_{index+1}.wav'
                with wave.open(str(filename),'wb') as f:
                    f.setnchannels(1);f.setsampwidth(2);f.setframerate(16000)
                    f.writeframes(b'\x00\x00'*int(duration*16000))
                values[index]['audio']=str(filename.resolve())
            draft_pub.publish(String(data=json.dumps(dict(frame_id='map',waypoints=values))))
            spin(.5)
            assert [w['audio'] for w in mission_states[-1]['waypoints']]==[w['audio'] for w in values]
        assert not requests and all(v==0 and w==0 for _,v,w in velocities)
        assert action('save').success and Path(mission_file).exists()
        assert action('clear').success;spin(.2);assert not mission_states[-1]['waypoints']
        assert action('load').success;spin(.5)
        assert len(mission_states[-1]['waypoints'])==2 and not requests
        if a.with_audio:
            assert [w['audio'] for w in mission_states[-1]['waypoints']]==[w['audio'] for w in values]
        assert action('start').success
        wait_until(lambda:len(requests)==1)
        first=requests[-1];spin(6)
        assert max(v for _,v,w in velocities)>.05,'First waypoint bridge rejected'
        assert len(requests)==1
        from copy import deepcopy
        stale=deepcopy(first);stale.header.stamp.nanosec=(stale.header.stamp.nanosec+1)%1000000000
        stale_pub.publish(stale);spin(.3);assert len(requests)==1
        move_to(halfway)
        original_q=q.copy()
        if a.auto_heading:
            q[:]=(Rotation.from_matrix(T[:3,:3].T)*Rotation.from_euler('z',yaw+math.pi)*Rotation.from_euler('x',math.pi)).as_quat()
        if a.with_audio:
            wait_until(lambda:any(e['event']=='playing' and e['token']==first.header.stamp.sec*1000000000+first.header.stamp.nanosec for _,e in audio_events))
            spin(.35);assert len(requests)==1,'Next goal issued before audio drained'
        wait_until(lambda:len(requests)==2)
        if a.with_audio:
            token=first.header.stamp.sec*1000000000+first.header.stamp.nanosec
            begin=next(t for t,e in audio_events if e['event']=='playing' and e['token']==token)
            audio_end=next(t for t,e in audio_events if e['event']=='finished' and e['token']==token)
            assert audio_end-begin>=1.1,'SDK acknowledgement was mistaken for playback completion'
            samples=[(v,w) for t,v,w in velocities if begin<=t<=audio_end]
            assert samples and all(v==0 and w==0 for v,w in samples),'Navigation moved during audio'
        q[:]=original_q
        second=requests[-1];second_started=time.monotonic();spin(6)
        assert max(v for t,v,w in velocities if t>=second_started)>.05,'Next fresh goal did not reach SDK bridge'
        stale_pub.publish(first);spin(.3);assert mission_states[-1]['active']
        move_to(end)
        if a.auto_heading:
            q[:]=(Rotation.from_matrix(T[:3,:3].T)*Rotation.from_euler('z',yaw+math.pi)*Rotation.from_euler('x',math.pi)).as_quat()
        wait_until(lambda:mission_states[-1]['state']=='completed')
        q[:]=original_q
        spin(1);stopped=time.monotonic();spin(.6)
        assert all(v==0 and w==0 for t,v,w in velocities if t>=stopped)
        assert len(requests)==2
        if a.with_audio:
            assert len([e for _,e in audio_events if e['event']=='finished'])==2
            assert all(e['dry_run'] for _,e in audio_events),'Audio test reached live SDK'
        terminal_checked=False
        if a.check_terminal_residue:
            manual=deepcopy(second);manual.header.stamp=node.get_clock().now().to_msg()
            desired=(Rotation.from_quat([manual.pose.orientation.x,manual.pose.orientation.y,
                                        manual.pose.orientation.z,manual.pose.orientation.w])*
                     Rotation.from_euler('z',.7)).as_quat()
            r=manual.pose.orientation;r.x,r.y,r.z,r.w=map(float,desired)
            goal_pub.publish(manual)
            wait_until(lambda:'braking_goal' in controller_states)
            wait_until(lambda:controller_states[-1]=='aligning_goal_yaw')
            injection=node.create_publisher(Twist,'/cmd_vel_preview',10)
            residue=Twist();residue.linear.x=.7;residue.angular.z=.8
            # Reproduce an OPEN_LOOP smoother retaining forward speed while turning.
            for _ in range(10):injection.publish(residue);spin(.03)
            guarded=time.monotonic()
            for _ in range(20):injection.publish(residue);spin(.03)
            samples=[(v,w) for t,v,w in velocities if t>=guarded]
            assert samples and all(v==0 for v,w in samples),'Smoother forward residue reached SDK during alignment'
            terminal_limit=cfg['controller']['terminal_max_angular']
            assert all(abs(w)<=terminal_limit+1e-6 for v,w in samples),'Angular smoother residue exceeded terminal cap'
            assert any(abs(w)>.05 for v,w in samples),'Terminal rotation never reached bridge'
            node.destroy_publisher(injection)
            q[:]=(Rotation.from_quat(desired)*Rotation.from_euler('x',math.pi)).as_quat()
            wait_until(lambda:controller_states[-1]=='goal_reached')
            q[:]=original_q;terminal_checked=True
        # Explicit cancellation clears planner/controller/bridge; retained draft does not restart.
        move_to(start);spin(.5);assert action('start').success;spin(4)
        assert action('cancel').success;spin(.5);stopped=time.monotonic();spin(1)
        assert mission_states[-1]['state']=='cancelled' and not mission_states[-1]['active']
        assert plans[-1]==0 and all(v==0 and w==0 for t,v,w in velocities if t>=stopped)
        count=len(requests);spin(.5);assert len(requests)==count
        if a.with_audio:
            assert action('start').success;spin(1);current=requests[-1];move_to(halfway)
            token=current.header.stamp.sec*1000000000+current.header.stamp.nanosec
            wait_until(lambda:any(e['event']=='playing' and e['token']==token for _,e in audio_events))
            assert action('cancel').success
            wait_until(lambda:any(e['event']=='stopped' and e['token']==token for _,e in audio_events))
            count=len(requests);spin(1.5)
            assert len(requests)==count and mission_states[-1]['state']=='cancelled'
            filename=Path(values[0]['audio']);backup=filename.read_bytes();filename.write_text('damaged media')
            assert not action('start').success
            spin(.3);assert len(requests)==count,'Invalid audio preflight sent a goal'
            filename.write_bytes(backup);move_to(start);spin(.5)
        # A normal RViz Goal takes over without the old queue overriding it.
        assert action('start').success;spin(1);goal();spin(.5)
        assert mission_states[-1]['state']=='single_goal' and not mission_states[-1]['active']
        # Stop through the original service must cancel a mission and prevent another Start.
        assert action('start').success;spin(3);motion_enable(False);spin(1)
        stopped=time.monotonic();assert not action('start').success;spin(.7)
        assert all(v==0 and w==0 for t,v,w in velocities if t>=stopped)
        assert max(v for _,v,w in velocities)<=a.expected_max_forward+1e-6,'Configured speed cap exceeded'
        report=dict(dry_run=True,auto_heading=a.auto_heading,terminal_residue_checked=terminal_checked,
            audio_playback_checked=a.with_audio,audio_cancel_checked=a.with_audio,audio_preflight_checked=a.with_audio,
            waypoints=[halfway.tolist(),end.tolist()],
            startup_and_draft_stay_still=True,save_load_stay_still=True,
            sequential_goal_requests=True,controller_completion_verified=True,
            stale_receipts_ignored=True,next_goal_bridge_accepted=True,
            completion_stops=True,cancel_clears_plan=True,single_goal_takes_over=True,
            explicit_stop_remains_disabled=True,goal_requests=len(requests),
            plan_messages=len(plans),max_forward=max(v for _,v,w in velocities),
            final_mission_state=mission_states[-1]['state'])
        (out/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
    finally:
        def pose_data(message):
            p=message.pose.position;q=message.pose.orientation
            return dict(frame=message.header.frame_id,
                token=message.header.stamp.sec*1000000000+message.header.stamp.nanosec,
                position=[p.x,p.y,p.z],orientation=[q.x,q.y,q.z,q.w])
        (out/'trace.json').write_text(json.dumps(dict(timeline=timeline,
            velocities=velocities,plans=plans,audio_events=audio_events,
            goals=[pose_data(m) for m in requests],reached=[pose_data(m) for m in reached]),indent=2))
        os.killpg(process.pid,signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node();rclpy.shutdown()
    print('Waypoint navigation dry-run passed; no hardware motion was performed')


if __name__=='__main__':main()
