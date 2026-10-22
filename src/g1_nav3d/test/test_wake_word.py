"""Wake prefixes, English boundaries and explicit follow-up expiry."""
from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.wake_word import WakeWordGate


@pytest.mark.parametrize('text',['你好eric','你好埃里克','埃里克','eric','Eric','ERIC','你好 Eric！','ＥＲＩＣ','你好，E r i c。'])
def test_requested_wake_aliases(text):
    gate=WakeWordGate();decision=gate.accept(text,10)
    assert decision.accepted and decision.fresh and decision.text==''
    assert gate.awake(24.99) and not gate.awake(25.)


@pytest.mark.parametrize('text',['America','Ericsson','Frederic','Eric_foo','这个人叫Eric','不要叫Eric','下一站','你好','介绍埃里克'])
def test_background_names_and_commands_do_not_wake(text):
    assert not WakeWordGate().accept(text,10).accepted


def test_combined_wake_and_question_and_speech_requires_new_wake():
    gate=WakeWordGate()
    d=gate.accept('你好，Eric，跳过第二站。',1)
    assert d.fresh and d.text=='跳过第二站。'
    assert gate.accept('下一站',2).accepted
    assert not gate.accept('下一站',3,followup=False).accepted
    gate.sleep()
    assert not gate.accept('下一站',4).accepted
    assert gate.accept('埃里克，下一站',5,followup=False).text=='下一站'


def test_followup_expires_and_disabled_mode_preserves_legacy():
    gate=WakeWordGate({'wake_session_seconds':2.})
    gate.accept('eric',0)
    assert not gate.accept('下一站',2.).accepted
    assert WakeWordGate({'wake_word_enabled':False}).accept('下一站',0,followup=False).accepted
    with pytest.raises(ValueError):WakeWordGate({'wake_session_seconds':float('inf')})
    with pytest.raises(ValueError):WakeWordGate({'wake_words':[]})
