"""Real DSP ABI, echo alignment, bounded VAD and MiniMax multipart protocol."""
from pathlib import Path
import io
import json
import sys
import wave

import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.speech_frontend import EchoReference, SpeexFrontend, UtteranceSegmenter, SAMPLES
from g1_nav3d.minimax_client import MiniMaxClient, ProviderError

FRAME=b'\0\0'*320


def test_vad_preroll_minimum_voice_and_quiet_endpoint():
    s=UtteranceSegmenter()
    for _ in range(20):assert s.push(FRAME,False) is None
    for _ in range(7):assert s.push(FRAME,True) is None
    assert s.push(FRAME,True)==('start',None)
    for _ in range(29):assert s.push(FRAME,False) is None
    event,pcm=s.push(FRAME,False)
    assert event=='end' and len(pcm)==58*640 and not s.started


def test_continuous_sound_is_bounded_and_cannot_retrigger_until_quiet():
    s=UtteranceSegmenter();events=[]
    for _ in range(1000):
        event=s.push(FRAME,True)
        if event:events.append(event)
    assert [e[0] for e in events]==['start','end']
    assert len(events[1][1])==750*640
    for _ in range(30):s.push(FRAME,False)
    for _ in range(8):event=s.push(FRAME,True)
    assert event==('start',None)


def test_speex_real_echo_cancels_and_webrtc_vad_rejects_silence():
    f=SpeexFrontend();rng=np.random.default_rng(11);residual=[]
    try:
        for i in range(200):
            far=rng.integers(-5000,5000,320,dtype=np.int16)
            out,voice,rms=f.process((far*.4).astype('<i2').tobytes(),far)
            if i>150:residual.append(rms)
        assert np.mean(residual)<50.,'Echo canceller must actually attenuate the known far-end signal'
        for _ in range(50):out,voice,rms=f.process(FRAME,np.zeros(320,dtype=np.int16))
        assert not voice and rms<10
    finally:f.close()


def test_reference_uses_sample_clock_and_stop_crops_future_audio(tmp_path):
    file=tmp_path/'audio.wav';samples=np.arange(16000,dtype='<i2')
    with wave.open(str(file),'wb') as w:
        w.setnchannels(1);w.setsampwidth(2);w.setframerate(16000);w.writeframes(samples.tobytes())
    r=EchoReference();r.add(dict(file=str(file),request_id='x',start_ns=1000000000,sample_offset=0,sample_count=16000))
    np.testing.assert_equal(r.at(1.02),samples[320:640])
    r.stop('x',1.03)
    assert np.count_nonzero(r.at(1.02))==160
    assert not r.at(1.04).any()


class Response:
    def __init__(self,data):self.data=data
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def read(self,n):return json.dumps(self.data).encode()


def test_asr_multipart_contains_wav_not_raw_pcm_and_no_disk_recording():
    c=MiniMaxClient(key_loader=lambda:'test');requests=[]
    c._request=lambda *a: requests.append(a) or Response(dict(text='下一站',duration=1.))
    assert c.transcribe(FRAME*50)=='下一站'
    endpoint,body,content=requests[0]
    assert endpoint=='speech_to_text' and 'multipart/form-data' in content
    assert b'asr-1.0' in body and b'audio/wav' in body
    offset=body.index(b'RIFF')
    with wave.open(io.BytesIO(body[offset:]),'rb') as w:
        assert w.getframerate()==16000 and w.getnchannels()==1 and w.getnframes()==16000
    assert c.transcribe(FRAME*50,lambda:True)=='' and len(requests)==1
    with pytest.raises(ProviderError):c.transcribe(b'bad')
    c._request=lambda *a:Response(dict(error='invalid'))
    with pytest.raises(ProviderError):c.transcribe(FRAME*50)
