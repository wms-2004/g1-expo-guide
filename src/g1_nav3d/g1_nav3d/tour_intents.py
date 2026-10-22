"""Fast explicit commands; ambiguous or negated instructions never move a robot."""
import re


def number(text):
    if text.isdecimal():
        return int(text)
    digits = {c: i for i, c in enumerate('零一二三四五六七八九')}
    digits['两'] = 2
    if text in digits:
        return digits[text]
    if re.fullmatch('[一二三四五六七八九]?十[一二三四五六七八九]?', text):
        a, b = text.split('十')
        return digits.get(a, 1)*10+digits.get(b, 0)
    return None


def explicit_command(text, route, ids):
    text = re.sub(r'[\s，。！？、,.!?]', '', text)
    text = re.sub(r'^(请|麻烦你|机器人|G1)', '', text, count=1)
    if any(w in text for w in ('不要', '别去', '别跳', '不能', '不想', '能否', '可以吗', '怎么', '为什么', '如果', '是否')):
        return None
    if text in ('下一站', '下一个点', '下一个站点', '去下一站', '前往下一站', '不用讲了去下一站', '直接去下一站'):
        return dict(action='next')
    if text in ('继续', '继续走', '继续导航', '继续导览', '继续讲解', '恢复导航'):
        return dict(action='resume')
    if text in ('暂停', '停一下', '暂停导航', '暂停讲解', '等一下', '停止讲解'):
        return dict(action='pause')
    if text in ('跳过下一站', '跳过下一个点', '跳过下一个站点'):
        return dict(action='skip', target=ids[1]) if len(ids) > 1 else dict(action='invalid')
    if text in ('跳过当前站', '跳过当前站点', '跳过这个点'):
        return dict(action='skip', target=ids[0]) if ids else dict(action='invalid')
    match = re.fullmatch(r'跳过(.+)', text)
    if match:
        target = match[1]
        n = re.fullmatch(r'第?([0-9零一二两三四五六七八九十]+)(?:号?站点|个点|站|点|号)', target)
        if n:
            value = number(n[1])
            return dict(action='skip', target=value-1) if value and value-1 in ids else dict(action='invalid')
        matches = [i for i, w in zip(ids, route) if w.get('name') == target]
        if len(matches) == 1:
            return dict(action='skip', target=matches[0])
        return dict(action='invalid')
    return None


def validate_model_command(call, text, route, ids):
    import json
    if call.get('name') != 'tour_command':
        return None
    # A model cannot turn an informational question or a quoted command into motion.
    if any(w in text for w in ('不', '别', '吗', '么', '?', '？', '如果', '是否', '“', '"',
                              '解释', '介绍', '讲', '知道', '询问')):
        return None
    try:
        args = json.loads(call['arguments'])
    except (KeyError, ValueError, TypeError):
        return None
    action = args.get('action')
    cues = {'next': ('下一',), 'skip': ('跳过',), 'resume': ('继续', '恢复'), 'pause': ('暂停', '停一下', '等一下')}
    if action not in cues or not any(c in text for c in cues[action]):
        return None
    if action == 'next' and not any(c in text for c in ('去', '走', '前往', '直接', '换')):
        return None
    if action == 'skip':
        target = args.get('target')
        if type(target) is not int or target-1 not in ids:
            return None
        mentioned = [number(m) for m in re.findall(r'第?([0-9零一二两三四五六七八九十]+)(?:号?站点|个点|站|点|号)', text)]
        names = [i+1 for i, w in zip(ids, route) if w.get('name') and w['name'] in text]
        if mentioned != [target] and names != [target]:
            return None
        return dict(action=action, target=target-1)
    return dict(action=action)
