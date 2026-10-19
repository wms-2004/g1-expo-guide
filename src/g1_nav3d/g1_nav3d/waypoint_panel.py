"""Small desktop control panel; ROS services also support headless operation."""
import json
import math
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path as FilePath
import uuid
import tkinter as tk
from tkinter import ttk, filedialog

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from scipy.spatial.transform import Rotation
from .audio import import_audio, audio_name


class WaypointPanel:
    def __init__(self, node, root):
        self.node, self.root = node, root
        self.values, self.active = [], False
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.import_future = None
        self.preview_id = None
        self.controls = []
        root.title('G1 航点任务')
        root.geometry('800x540')
        ttk.Label(root, text='RViz 选“航点方向”：按住选位置，拖出方向，松开加入；坐标单位为米',
                  padding=8).pack(anchor='w')
        self.table = ttk.Treeview(root, columns=('n','x','y','yaw','audio'), show='headings', height=9)
        for name, label, width in (('n','序号',50),('x','X',105),('y','Y',105),('yaw','朝向 °',100),('audio','到点音频',320)):
            self.table.heading(name,text=label); self.table.column(name,width=width)
        self.table.pack(fill='both',expand=True,padx=8)
        self.table.bind('<<TreeviewSelect>>', self.select)
        fields = ttk.Frame(root); fields.pack(fill='x',padx=8,pady=5)
        self.entries = []
        for text in ('X','Y','朝向 °（留空自动）'):
            ttk.Label(fields,text=text).pack(side='left')
            entry = ttk.Entry(fields,width=10); entry.pack(side='left',padx=3); self.entries.append(entry)
        edits = ttk.Frame(root); edits.pack(fill='x',padx=8,pady=3)
        for text, callback in (('添加',self.add),('修改选中',self.update),('上移',lambda:self.move(-1)),
                               ('下移',lambda:self.move(1)),('删除选中',self.delete)):
            button = ttk.Button(edits,text=text,command=callback); button.pack(side='left',padx=2)
            self.controls.append(button)
        sounds = ttk.Frame(root); sounds.pack(fill='x',padx=8,pady=5)
        for text, callback in (('选择/更换音频', self.choose_audio), ('清除音频', self.clear_audio),
                               ('机身试听', self.preview), ('停止试听', self.stop_preview)):
            button = ttk.Button(sounds,text=text,command=callback); button.pack(side='left',padx=2)
            self.controls.append(button)
        self.audio_label = tk.StringVar(value='选中一个航点即可添加独立音频（WAV、MP3、OGG、FLAC 等）')
        ttk.Label(root,textvariable=self.audio_label,wraplength=770,padding=8).pack(anchor='w')
        actions = ttk.Frame(root); actions.pack(fill='x',padx=8,pady=5)
        for text, action in (('开始执行','start'),('取消并停车','cancel'),('清空','clear'),('保存','save'),('载入','load')):
            button = ttk.Button(actions,text=text,command=lambda key=action:self.service(key))
            button.pack(side='left',padx=2)
            if action != 'cancel': self.controls.append(button)
        self.message = tk.StringVar(value='等待导航节点…')
        ttk.Label(root,textvariable=self.message,wraplength=770,padding=8).pack(anchor='w')
        self.mode_hint = tk.StringVar(value='')
        ttk.Label(root,textvariable=self.mode_hint,wraplength=770,padding=8).pack(anchor='w')
        self.pose_pub = node.create_publisher(PoseStamped,'/nav3d/waypoint_pose',10)
        self.draft_pub = node.create_publisher(String,'/nav3d/waypoint_draft',10)
        self.audio_pub = node.create_publisher(String,'/nav3d/audio/request',10)
        self.clients = {key:node.create_client(Trigger,'/nav3d/waypoints/'+key)
                        for key in ('start','cancel','clear','save','load')}
        node.create_subscription(String,'/nav3d/waypoint_state',self.state,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(String,'/nav3d/audio/status',self.audio_state,
                                 QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.spin()

    def spin(self):
        if rclpy.ok():
            rclpy.spin_once(self.node,timeout_sec=0.)
            if self.import_future is not None and self.import_future.done():
                future, self.import_future = self.import_future, None
                try:
                    filename = future.result()
                    index, before = self.import_target
                    if self.active or self.values != before:
                        raise ValueError('导入期间航点已变化，请重新选中航点并选择文件')
                    values = deepcopy(self.values); values[index]['audio'] = filename
                    self.publish(values)
                    self.message.set('音频已导入并加入选中航点')
                except Exception as exc:
                    self.message.set(str(exc))
                self.update_controls()
            self.root.after(30,self.spin)
        else:
            self.close()

    def state(self,msg):
        data = json.loads(msg.data)
        dwell = float(data.get('waypoint_dwell_seconds', 5.))
        behavior = f'到站停车{dwell:g}秒后继续下一点' if dwell > 0 else '进入站点范围直接去下一点'
        if data.get('waypoint_align_heading', False):
            degrees = math.degrees(float(data.get('waypoint_yaw_tolerance', math.radians(10))))
            behavior = f'位置与朝向（约±{degrees:g}°）同时进入范围即确认到站，停{dwell:g}秒后继续，不反复纠正'
        self.mode_hint.set(f'整条路线：{behavior}；到点音频不参与本次任务。'
                           if data.get('continuous', False) else '')
        self.active = data['active']
        self.update_controls()
        self.message.set(data['message'])
        if data['waypoints'] == self.values: return
        selection = self.table.selection()
        old = int(selection[0]) if selection else None
        self.values = data['waypoints']
        self.table.delete(*self.table.get_children())
        for i,w in enumerate(self.values):
            x,y,_ = w['position']; q = w['orientation']
            yaw = '自动' if q is None else f'{Rotation.from_quat(q).as_euler("xyz")[2]*180/math.pi:.1f}'
            audio = audio_name(w['audio']) if w.get('audio') else '无'
            self.table.insert('', 'end', iid=str(i), values=(i+1,f'{x:.3f}',f'{y:.3f}',yaw,audio))
        if old is not None and old < len(self.values):
            self.table.selection_set(str(old)); self.select()
        elif not self.values: self.audio_label.set('选中一个航点即可添加独立音频')

    def selected(self):
        selection = self.table.selection()
        if not selection: raise ValueError('请先选择一个航点')
        return int(selection[0])

    def select(self,event=None):
        if not self.table.selection(): return
        w = self.values[self.selected()]
        q = w['orientation']
        vals = [str(w['position'][0]),str(w['position'][1]),
                '' if q is None else str(Rotation.from_quat(q).as_euler('xyz')[2]*180/math.pi)]
        for entry,value in zip(self.entries,vals):
            entry.delete(0,'end'); entry.insert(0,value)
        self.audio_label.set(w.get('audio') or '此航点未设置音频')

    def pose(self,w):
        p = PoseStamped(); p.header.frame_id = 'map'; p.header.stamp = self.node.get_clock().now().to_msg()
        p.pose.position.x,p.pose.position.y,p.pose.position.z = map(float,w['position'])
        p.pose.orientation.w = 0.  # Explicit sentinel: ROS defaults to identity, not automatic yaw.
        if w['orientation'] is not None:
            q = p.pose.orientation; q.x,q.y,q.z,q.w = w['orientation']
        return p

    def input(self):
        x,y = [float(e.get()) for e in self.entries[:2]]
        text = self.entries[2].get().strip()
        yaw = None if not text else math.radians(float(text))
        return dict(position=[x,y,0.],orientation=None if yaw is None else
                    [0.,0.,math.sin(yaw/2),math.cos(yaw/2)])

    def edit(self,callback):
        try:
            if self.active: raise ValueError('请先取消任务再编辑')
            if self.import_future is not None: raise ValueError('音频正在导入，请稍候')
            callback()
        except (ValueError,IndexError) as exc:
            self.message.set(str(exc))

    def publish(self,values):
        self.draft_pub.publish(String(data=json.dumps(dict(frame_id='map',waypoints=values),ensure_ascii=False)))

    def add(self): self.edit(lambda:self.publish(self.values+[self.input()]))

    def update(self):
        def work():
            vals = deepcopy(self.values); index = self.selected()
            value = self.input(); value['audio'] = vals[index].get('audio','')
            vals[index] = value; self.publish(vals)
        self.edit(work)

    def delete(self):
        def work():
            vals = list(self.values); del vals[self.selected()]; self.publish(vals)
        self.edit(work)

    def move(self,direction):
        def work():
            i = self.selected(); j = i+direction
            if not 0<=j<len(self.values): return
            vals = list(self.values); vals[i],vals[j] = vals[j],vals[i]; self.publish(vals)
        self.edit(work)

    def update_controls(self):
        state = 'disabled' if self.active or self.import_future is not None else 'normal'
        for button in self.controls: button.configure(state=state)

    def choose_audio(self):
        def work():
            index = self.selected()
            filename = filedialog.askopenfilename(parent=self.root,title='选择此航点到点播放的音频',
                filetypes=[('音频文件','*.wav *.mp3 *.ogg *.oga *.flac *.m4a *.aac *.opus'),('全部文件','*')])
            if not filename: return
            self.import_target = (index,deepcopy(self.values))
            self.import_future = self.pool.submit(import_audio,filename)
            self.message.set('正在导入音频…'); self.update_controls()
        self.edit(work)

    def clear_audio(self):
        def work():
            values = deepcopy(self.values); values[self.selected()]['audio'] = ''; self.publish(values)
        self.edit(work)

    def preview(self):
        def work():
            filename = self.values[self.selected()].get('audio','')
            if not filename: raise ValueError('此航点尚未选择音频')
            self.stop_preview(); self.preview_id = uuid.uuid4().hex
            self.audio_pub.publish(String(data=json.dumps(dict(action='play',request_id=self.preview_id,
                token=0,file=str(FilePath(filename).expanduser().resolve())))))
            self.message.set('机身试听中…')
        self.edit(work)

    def stop_preview(self):
        if self.preview_id is not None:
            if rclpy.ok():
                self.audio_pub.publish(String(data=json.dumps(dict(action='stop',request_id=self.preview_id,token=0))))
            self.preview_id = None

    def audio_state(self,msg):
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict): return
            if self.preview_id is None or event.get('request_id') != self.preview_id: return
            if event.get('event') in ('finished','stopped','error'):
                self.message.set('试听完成' if event['event']=='finished' else
                                 '试听已停止' if event['event']=='stopped' else '试听失败：'+event.get('message',''))
                self.preview_id = None
        except (ValueError,TypeError): pass

    def close(self):
        if getattr(self,'_closed',False): return
        self._closed = True
        self.stop_preview()
        self.pool.shutdown(wait=False,cancel_futures=True)
        self.root.destroy()

    def service(self,key):
        if self.import_future is not None and key != 'cancel':
            self.message.set('音频正在导入，请稍候'); return
        if key == 'start': self.stop_preview()
        client = self.clients[key]
        if not client.service_is_ready():
            self.message.set('导航服务未就绪'); return
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda f:self.message.set(f.result().message if f.result() else '操作失败'))


def main():
    rclpy.init(); node = Node('nav3d_waypoint_panel')
    try:
        root = tk.Tk(); WaypointPanel(node,root); root.mainloop()
    except (KeyboardInterrupt,tk.TclError) as exc:
        node.get_logger().info(f'航点面板关闭：{exc}')
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
