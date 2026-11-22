"""Small desktop control panel; ROS services also support headless operation."""
import json
import math
import threading
import time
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
from std_srvs.srv import Trigger, SetBool
from scipy.spatial.transform import Rotation
from .audio import import_audio, audio_name, audio_duration
from .minimax_client import MiniMaxClient, ProviderError
from .params import load_config


class WaypointPanel:
    def __init__(self, node, root):
        self.node, self.root = node, root
        self.values, self.active = [], False
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.import_future = None
        self.preview_id = None
        self.preview_future = None
        self.preview_cancel = threading.Event()
        self.preview_deadline = None
        self.audio_ready_time = 0.
        node.declare_parameter('config_file', '')
        config = node.get_parameter('config_file').value or None
        if config and config.startswith('package://g1_nav3d'):
            from ament_index_python.packages import get_package_share_directory
            config = config.replace('package://g1_nav3d', get_package_share_directory('g1_nav3d'))
        self.preview_client = MiniMaxClient(load_config(config).get('tour', {}))
        self.controls = []
        root.title('G1 航点任务')
        root.geometry('920x860')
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
        ttk.Label(fields, text='站点名称').pack(side='left')
        self.station_name = ttk.Entry(fields, width=22); self.station_name.pack(side='left', padx=3)
        ttk.Label(root, text='本站讲解文字（留空时使用已有音频；都为空则保持原有 5 秒停留）').pack(anchor='w', padx=8)
        self.narration = tk.Text(root, height=4, wrap='word'); self.narration.pack(fill='x', padx=8)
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
        self.preview_message = tk.StringVar(value='机身试听：优先使用当前讲解文字，否则播放已导入音频')
        ttk.Label(root,textvariable=self.preview_message,wraplength=880).pack(anchor='w',padx=8)
        actions = ttk.Frame(root); actions.pack(fill='x',padx=8,pady=5)
        for text, action in (('开始执行','start'),('取消并停车','cancel'),('清空','clear'),('保存','save'),('载入','load')):
            button = ttk.Button(actions,text=text,command=lambda key=action:self.service(key))
            button.pack(side='left',padx=2)
            if action != 'cancel': self.controls.append(button)
        self.message = tk.StringVar(value='等待导航节点…')
        ttk.Label(root,textvariable=self.message,wraplength=770,padding=8).pack(anchor='w')
        self.mode_hint = tk.StringVar(value='')
        ttk.Label(root,textvariable=self.mode_hint,wraplength=770,padding=8).pack(anchor='w')
        self.tour_status = tk.StringVar(value='等待对话节点…')
        ttk.Label(root, textvariable=self.tour_status, wraplength=880).pack(anchor='w', padx=8)
        self.chat = tk.Text(root, height=7, wrap='word', state='disabled')
        self.chat.pack(fill='both', expand=True, padx=8)
        chat_row = ttk.Frame(root); chat_row.pack(fill='x', padx=8, pady=5)
        self.chat_entry = ttk.Entry(chat_row); self.chat_entry.pack(side='left', fill='x', expand=True)
        self.chat_entry.bind('<Return>', lambda e:self.send_text())
        ttk.Button(chat_row, text='发送 / 打断', command=self.send_text).pack(side='left')
        for text in ('继续', '下一站', '暂停'):
            ttk.Button(chat_row, text=text, command=lambda t=text:self.send_text(t)).pack(side='left')
        self.tour_input = node.create_publisher(String, '/nav3d/tour/input', 10)
        self.microphone_enabled = True
        self.microphone_client = node.create_client(SetBool, '/nav3d/asr/enable')
        self.microphone_button = ttk.Button(chat_row, text='麦克风开/关', command=self.toggle_microphone)
        self.microphone_button.pack(side='left')
        node.create_subscription(String, '/nav3d/tour/output', self.tour_output, 20)
        node.create_subscription(String, '/nav3d/tour/status', self.tour_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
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
            self.poll_preview()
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
        if data.get('tour_enabled'):
            behavior = '到站位置与朝向确认后讲解，至少停留5秒，讲完再继续；对话暂停行走，说“继续”恢复'
        self.mode_hint.set(f'整条路线：{behavior}。'
                           if data.get('continuous', False) else '')
        if data['active'] and not self.active:
            self.stop_preview()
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
            audio = (w.get('name', f'站点{i+1}')+' · '+
                     ('文字讲解' if w.get('narration') else audio_name(w['audio']) if w.get('audio') else '无讲解'))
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
        self.station_name.delete(0, 'end'); self.station_name.insert(0, w.get('name', ''))
        self.narration.delete('1.0', 'end'); self.narration.insert('1.0', w.get('narration', ''))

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
                    [0.,0.,math.sin(yaw/2),math.cos(yaw/2)],
                    name=self.station_name.get().strip(), narration=self.narration.get('1.0','end').strip())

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
            self.selected()
            text = self.narration.get('1.0', 'end').strip()
            filename = self.values[self.selected()].get('audio','')
            if not text and not filename: raise ValueError('请先填写本站讲解文字，或选择音频文件')
            if len(text) > 2000: raise ValueError('一次试听最多 2000 字，请缩短讲解文字')
            if time.monotonic()-self.audio_ready_time > 3. or not self.audio_pub.get_subscription_count():
                raise ValueError('机身音频服务未就绪，请检查音频节点')
            if self.preview_future is not None and not self.preview_future.done():
                raise ValueError('正在结束上一次语音合成，请稍候再试听')
            self.stop_preview(); self.preview_id = uuid.uuid4().hex
            if text:
                self.preview_cancel = threading.Event()
                cancelled = self.preview_cancel
                self.preview_future = self.pool.submit(self.preview_client.synthesize, text, cancelled.is_set)
                self.preview_message.set('正在合成讲解文字…（使用当前输入框，尚未保存也可试听）')
            else:
                self.play_preview(filename)
        def checked():
            try: work()
            except (ValueError, IndexError) as exc:
                self.preview_message.set(str(exc))
        self.edit(checked)

    def play_preview(self, filename):
        duration = audio_duration(filename)
        self.preview_deadline = time.monotonic()+duration+10.
        self.audio_pub.publish(String(data=json.dumps(dict(action='play',request_id=self.preview_id,
            token=0,file=str(FilePath(filename).expanduser().resolve())))))
        self.preview_message.set('机身试听中…')

    def poll_preview(self):
        if self.preview_future is not None and self.preview_future.done():
            future, self.preview_future = self.preview_future, None
            try:
                filename = future.result()
                if self.preview_id is not None and not self.preview_cancel.is_set():
                    if self.active: raise ValueError('任务已开始，已取消试听')
                    if not filename: raise ValueError('语音合成未生成音频')
                    if time.monotonic()-self.audio_ready_time > 3.:
                        raise ValueError('机身音频服务离线，未播放')
                    self.play_preview(filename)
            except Exception as exc:
                if self.preview_id is not None:
                    self.stop_preview()
                    detail = str(exc) if isinstance(exc, (ValueError, ProviderError)) else type(exc).__name__
                    self.preview_message.set('试听失败：'+detail)
        if self.preview_id is not None and self.preview_deadline is not None:
            if time.monotonic() > self.preview_deadline:
                self.stop_preview()
                self.preview_message.set('试听超时：未收到播放完成回执，请检查机身音频节点')

    def stop_preview(self):
        self.preview_cancel.set()
        self.preview_deadline = None
        if self.preview_id is not None:
            if rclpy.ok():
                self.audio_pub.publish(String(data=json.dumps(dict(action='stop',request_id=self.preview_id,token=0))))
            self.preview_id = None
            self.preview_message.set('试听已停止')

    def audio_state(self,msg):
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict): return
            if event.get('event') == 'ready':
                self.audio_ready_time = time.monotonic()
                return
            if self.preview_id is None or event.get('request_id') != self.preview_id: return
            if event.get('event') in ('finished','stopped','error'):
                self.preview_message.set('试听完成' if event['event']=='finished' else
                                 '试听已停止' if event['event']=='stopped' else '试听失败：'+event.get('message',''))
                self.preview_id = None
                self.preview_deadline = None
        except (ValueError,TypeError): pass

    def close(self):
        if getattr(self,'_closed',False): return
        self._closed = True
        self.stop_preview()
        self.pool.shutdown(wait=False,cancel_futures=True)
        self.root.destroy()

    def send_text(self, text=None):
        text = self.chat_entry.get().strip() if text is None else text
        if text:
            self.tour_input.publish(String(data=text))
            self.chat_entry.delete(0, 'end')

    def tour_state(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('asr') == 'minimax':
                self.microphone_button.configure(state='normal')
                self.microphone_enabled = data.get('asr_enabled', False)
                asr = ('MiniMax ASR：'+('麦克风已连接' if data.get('asr_connected') else '等待麦克风')
                       if self.microphone_enabled else 'MiniMax ASR：麦克风已关闭')
            else:
                self.microphone_button.configure(state='disabled')
                asr = '官方ASR发布端存在' if data.get('asr_publishers') else '未发现官方ASR发布端'
            wake = '无需唤醒'
            if data.get('wake_word_enabled'):
                words = ' / '.join(data.get('wake_words') or ['小天'])
                wake = '已唤醒' if data.get('voice_awake') else f'唤醒：{words}'
            self.tour_status.set(f'{data["model"]} | {asr} | {wake} | {data["message"]}')
        except (ValueError, KeyError, TypeError):
            pass

    def toggle_microphone(self):
        if not self.microphone_client.service_is_ready():
            self.tour_status.set('麦克风服务未就绪'); return
        request = SetBool.Request(); request.data = not self.microphone_enabled
        future = self.microphone_client.call_async(request)
        future.add_done_callback(lambda f:self.message.set(f.result().message if f.result() else '操作失败'))

    def tour_output(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('role') == 'assistant_delta':
                return  # Final message avoids duplicate text in this compact transcript.
            names = dict(user='你', assistant='G1', system='任务', narration='讲解', error='错误')
            line = names.get(data.get('role'), 'G1')+'：'+data['text']+'\n'
            self.chat.configure(state='normal'); self.chat.insert('end', line)
            if int(self.chat.index('end-1c').split('.')[0]) > 250:
                self.chat.delete('1.0', '100.0')
            self.chat.see('end'); self.chat.configure(state='disabled')
        except (ValueError, KeyError, TypeError):
            pass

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
