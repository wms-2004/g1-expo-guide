"""Editable waypoint drafts and timestamp-qualified sequential execution."""
from copy import deepcopy
import math
import os
from pathlib import Path
import tempfile

import numpy as np
import yaml


def validate_waypoints(values):
    if not isinstance(values, list) or len(values) > 500:
        raise ValueError('航点必须是列表，最多 500 个')
    result = []
    for value in values:
        if isinstance(value, dict):
            position = value['position']
            orientation = value.get('orientation')
            audio = value.get('audio', '')
        else:  # Existing mission YAML: [x, y, z] or [x, y, z, yaw].
            if not isinstance(value, (list, tuple)) or len(value) not in (3, 4):
                raise ValueError('航点格式为 [x,y,z] 或 [x,y,z,yaw(rad)]')
            position = value[:3]
            orientation = None if len(value) == 3 else [0., 0., math.sin(value[3]/2), math.cos(value[3]/2)]
            audio = ''
        p = np.asarray(position, float)
        if p.shape != (3,) or not np.isfinite(p).all():
            raise ValueError('航点坐标必须为三个有限数值')
        q = None if orientation is None else np.asarray(orientation, float)
        if q is not None:
            if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-6:
                raise ValueError('航点四元数无效')
            q = (q / np.linalg.norm(q)).tolist()
        if not isinstance(audio, str) or '\x00' in audio or len(audio) > 4096:
            raise ValueError('音频文件路径无效')
        item = dict(position=p.tolist(), orientation=q, audio=audio.strip())
        for field, limit in (('name', 80), ('narration', 9000)):
            text = value.get(field, '') if isinstance(value, dict) else ''
            if not isinstance(text, str) or '\x00' in text or len(text) > limit:
                raise ValueError(f'{field} 必须为不超过 {limit} 字的文本')
            # Keep old mission serialization compatible when fields are absent.
            if text.strip():
                item[field] = text.strip()
        result.append(item)
    return result


class WaypointQueue:
    def __init__(self):
        self.draft = []
        self.route = []
        self.index = 0
        self.active = False
        self.token = None
        self.state = 'idle'

    def replace(self, values):
        if self.active:
            raise ValueError('任务执行中，请先取消再修改航点')
        self.draft = validate_waypoints(values)
        self.state = 'draft'

    def start(self):
        if self.active:
            raise ValueError('航点任务已在执行')
        if not self.draft:
            raise ValueError('请先添加航点')
        self.route = deepcopy(self.draft)
        self.index, self.token, self.active, self.state = 0, None, True, 'running'

    def reached(self, token):
        if not self.active or self.token is None or token != self.token:
            return False
        self.token = None
        self.index += 1
        if self.index == len(self.route):
            self.active, self.state = False, 'completed'
        return True

    def arrive(self, token):
        """Keep the current receipt until standing and audio both finish."""
        if not self.active or self.state != 'running' or self.token is None or token != self.token:
            return False
        self.state = 'settling'
        return True

    def finish_stop(self, token):
        if self.state not in ('settling', 'playing', 'audio_settling'):
            return False
        if not self.reached(token):
            return False
        if self.active:
            self.state = 'running'
        return True

    def cancel(self, reason='cancelled'):
        self.active, self.token, self.state = False, None, reason


def read_mission(filename, frame='map'):
    with Path(filename).expanduser().open() as stream:
        cfg = yaml.safe_load(stream) or {}
    if cfg.get('frame_id', frame) != frame:
        raise ValueError(f'保存的航点必须在 {frame} 坐标系')
    return validate_waypoints(cfg.get('waypoints', []))


def save_mission(filename, values, frame='map'):
    """Atomic replacement; retain any existing blocked/free zones."""
    path = Path(filename).expanduser()
    cfg = {}
    if path.exists():
        with path.open() as stream:
            cfg = yaml.safe_load(stream) or {}
    cfg.update(frame_id=frame, waypoints=validate_waypoints(values))
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=path.name+'.', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as stream:
            yaml.safe_dump(cfg, stream, allow_unicode=True, sort_keys=False)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
