"""Import media into persistent, SDK-compatible 16 kHz mono PCM WAV assets."""
import hashlib
from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile
import wave


def audio_name(filename):
    return re.sub(r'_[0-9a-f]{16}(?=\.wav$)', '', Path(filename).name)


def audio_duration(filename):
    path = Path(filename).expanduser()
    if not path.is_file():
        raise ValueError(f'音频文件不存在：{path}')
    try:
        with wave.open(str(path), 'rb') as stream:
            if (stream.getnchannels(), stream.getsampwidth(), stream.getframerate(), stream.getcomptype()) != (1, 2, 16000, 'NONE'):
                raise ValueError('请在面板重新选择音频，转换为 16kHz 单声道 WAV')
            frames = stream.getnframes()
            if not 0 < frames <= 16000*600:
                raise ValueError('音频必须非空且不超过 10 分钟')
            # Header alone cannot prove that the declared samples exist.
            remaining = frames*2
            while remaining:
                data = stream.readframes(min(16000, (remaining+1)//2))
                if not data:
                    raise ValueError('音频文件不完整')
                remaining -= len(data)
            return frames/16000.
    except (wave.Error, EOFError) as exc:
        raise ValueError(f'音频格式无效：{path.name}') from exc


def import_audio(filename, directory=None):
    """Content-addressed copy: moving the original file does not break a mission."""
    source = Path(filename).expanduser().resolve()
    if not source.is_file():
        raise ValueError('请选择一个现有音频文件')
    if source.stat().st_size > 100*1024*1024:
        raise ValueError('音频文件不能超过 100 MB')
    digest = hashlib.sha256()
    with source.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            digest.update(block)
    directory = Path(directory or Path.home()/'nav_ws/audio').expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    name = re.sub(r'[^\w.\-]+', '_', source.stem)[:80] or 'audio'
    target = directory/(name+'_'+digest.hexdigest()[:16]+'.wav')
    if target.is_file():
        audio_duration(target)
        return str(target.resolve())
    fd, temporary = tempfile.mkstemp(prefix='import_', suffix='.wav', dir=directory)
    os.close(fd)
    try:
        try:
            audio_duration(source)
            shutil.copyfile(source, temporary)
        except ValueError:
            try:
                subprocess.run(['ffmpeg', '-nostdin', '-hide_banner', '-loglevel', 'error', '-y',
                    '-i', str(source), '-vn', '-t', '601', '-ar', '16000', '-ac', '1',
                    '-c:a', 'pcm_s16le', temporary], check=True, timeout=45,
                    stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            except FileNotFoundError as exc:
                raise ValueError('缺少 ffmpeg，无法导入此音频格式') from exc
            except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
                raise ValueError('无法解码音频，请检查文件') from exc
        audio_duration(temporary)
        os.replace(temporary, target)
        return str(target.resolve())
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
