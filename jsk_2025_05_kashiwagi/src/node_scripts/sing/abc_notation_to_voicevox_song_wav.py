#!/usr/bin/env python3
"""Local VOICEVOX singing CLI for a subset of tts.quest/abc."""
import argparse
import math
import re
from fractions import Fraction
from pathlib import Path
import requests

BASE = 'http://127.0.0.1:50021'
TOKEN = re.compile(r'(?:(?P<lyric>[ぁ-ゖァ-ヺ]{1,2})(?P<acc>\^\^|__|\^|_|=)?(?P<pitch>[A-Ga-g])(?P<oct>[\x27,]*)|(?P<rest>z))(?P<length>\d+(?:/\d+)?|/\d+)?')
PITCH = dict(C=60,D=62,E=64,F=65,G=67,A=69,B=71)
ACC = {None:0,'=':0,'^':1,'^^':2,'_':-1,'__':-2}

def parse_score(text, bpm, frame_rate):
    lines = [s.strip() for s in text.splitlines() if s.strip()]
    if not lines:
        raise ValueError('楽譜が空です')
    # A standalone title is allowed on the first line.
    if not any(TOKEN.fullmatch(t) for t in lines[0].split()):
        lines = lines[1:]
    tokens = ' '.join(lines).split()
    if not tokens:
        raise ValueError('音符がありません')
    pause = lambda n: dict(key=None, frame_length=n, lyric='')
    notes = [pause(max(1, round(frame_rate * 0.2)))]
    elapsed = Fraction(0)
    last = 0
    scale = 60 / bpm * frame_rate
    for token in tokens:
        m = TOKEN.fullmatch(token)
        if not m:
            raise ValueError(f'未対応の楽譜要素: {token}')
        g = m.groupdict()
        length = g['length'] or '1'
        duration = Fraction('1'+length if length.startswith('/') else length)
        if duration <= 0:
            raise ValueError(f'音長は正数にしてください: {token}')
        elapsed += duration
        end = round(float(elapsed) * scale)
        frames = end - last
        last = end
        if frames < 1:
            raise ValueError(f'音符が短すぎます: {token}')
        if g['rest']:
            notes.append(pause(frames))
        else:
            p = g['pitch']
            key = PITCH[p.upper()] + 12 * (p.islower() + g['oct'].count("'") - g['oct'].count(',')) + ACC[g['acc']]
            if not 0 <= key <= 127:
                raise ValueError(f'MIDI音高の範囲外: {token}')
            lyric = ''.join(chr(ord(c)+96) if 'ぁ' <= c <= 'ゖ' else c for c in g['lyric'])
            notes.append(dict(key=key, frame_length=frames, lyric=lyric))
    notes.append(pause(max(1, round(frame_rate * 0.2))))
    return {'notes':notes}

def api(path, body=None, speaker=None):
    params = {} if speaker is None else {'speaker':speaker}
    response = requests.request('GET' if body is None else 'POST', BASE+path, params=params, json=body, timeout=(10,600))
    if not response.ok:
        raise RuntimeError(f'{path}: HTTP {response.status_code}: {response.text}')
    return response.content if path == '/frame_synthesis' else response.json()

def resolve_voice(singers, voice):
    styles = [(s['name'], t) for s in singers for t in s['styles']]
    teachers = [t for _,t in styles if t.get('type') in ('sing','singing_teacher')]
    decoder = []
    for name, t in styles:
        if t.get('type') != 'frame_decode':
            continue
        label = name+'-'+t['name']
        if voice in (label, label+'ハミング', label+'（ハミング）', str(t['id'])):
            decoder.append(t)
    if len(decoder) != 1:
        available = '\n'.join(f"  {name}-{t['name']} ({t['id']})" for name,t in styles if t.get('type') == 'frame_decode')
        raise ValueError(f'声が一意に見つかりません: {voice}\n利用可能な声:\n{available}')
    teacher = next((t for t in teachers if t['id']==6000), None)
    if teacher is None:
        raise ValueError('歌唱教師モデル ID 6000 がありません。VOICEVOX Engineのモデルを確認してください。')
    return teacher['id'], decoder[0]['id']

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('voice')
    parser.add_argument('tempo', type=float)
    args = parser.parse_args()
    if not math.isfinite(args.tempo) or args.tempo <= 0:
        parser.error('テンポは有限の正数にしてください')
    try:
        teacher, singer = resolve_voice(api('/singers'), args.voice)
        rate = api('/engine_manifest')['frame_rate']
        score = parse_score(args.file.read_text(encoding='utf-8-sig'), args.tempo, rate)
        query = api('/sing_frame_audio_query', score, teacher)
        wav = api('/frame_synthesis', query, singer)
        output = args.file.with_suffix('.wav')
        output.write_bytes(wav)
        print(output)
    except (OSError, ValueError, RuntimeError, requests.RequestException) as e:
        parser.exit(1, f'Error: {e}\n')

if __name__ == '__main__':
    main()
