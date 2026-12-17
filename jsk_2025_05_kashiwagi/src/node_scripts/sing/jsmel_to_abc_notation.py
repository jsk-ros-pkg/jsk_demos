#!/usr/bin/env python3
"""JSMel → VOICEVOX humming WAV (Mac/local engine)."""
import argparse
import difflib
import math
import os
import re
import unicodedata
from fractions import Fraction
from pathlib import Path
import requests

BASE = os.getenv('VOICEVOX_URL', 'http://127.0.0.1:50021').rstrip('/')
ROOT = Path(__file__).resolve().parent
ID = re.compile(r'[A-Z]\d{3}', re.I)

def norm(s):
    return re.sub(r'\s+', '', unicodedata.normalize('NFKC', str(s)).casefold())

def catalog(root):
    from openpyxl import load_workbook  # 曲名リストを読むときだけ必要
    pitches = {}
    for p in sorted(root.rglob('P_*.txt')):
        sid = p.stem[2:].upper()
        d = p.with_name('D_' + p.stem[2:] + '.txt')
        if d.is_file():
            if sid in pitches and pitches[sid] != (p,d):
                raise ValueError(f'楽譜IDが重複: {sid}')
            pitches[sid] = (p,d)
    if not pitches:
        raise ValueError(f'音高・音長ファイルが見つかりません: {root}')
    records = []
    for path in sorted(root.rglob('*.xlsx')):
        if path.name.startswith('~$'): continue
        book = load_workbook(path, read_only=True, data_only=True)
        try:
            for sheet in book:
                title_cols = set()
                for row in sheet.iter_rows(values_only=True):
                    vals = ['' if v is None else str(v).strip() for v in row]
                    ids = [v.upper() for v in vals if ID.fullmatch(v)]
                    if not ids:
                        for i,v in enumerate(vals):
                            h = norm(v)
                            if ('songtitle' in h or 'songname' in h or '曲名' in h or '楽曲名' in h) and 'songbook' not in h:
                                title_cols.add(i)
                        continue
                    if len(set(ids)) != 1: continue
                    names = [vals[i] for i in sorted(title_cols) if i < len(vals) and vals[i]]
                    if not names: names = [v for v in vals if v and not ID.fullmatch(v)]
                    records.append((ids[0], names))
        finally: book.close()
    return pitches, records

def select(title, pitches, records):
    if title.upper() in pitches: return title.upper()
    q = norm(title)
    matches = sorted({sid for sid,names in records if sid in pitches and any(norm(n)==q for n in names)})
    if len(matches)==1: return matches[0]
    if len(matches)>1: raise ValueError('同名曲があります。曲名の代わりに楽曲IDを指定してください: '+', '.join(matches))
    unavailable = sorted({sid for sid,names in records if any(norm(n)==q for n in names)})
    if unavailable: raise ValueError('メタデータにはありますが旋律ファイルがありません: '+', '.join(unavailable))
    candidates = {norm(n):(n,sid) for sid,names in records if sid in pitches for n in names}
    close = difflib.get_close_matches(q, candidates, n=8, cutoff=.35)
    raise ValueError('曲名が見つかりません。候補: '+', '.join(f'{candidates[x][0]} ({candidates[x][1]})' for x in close))

def tokens(path):
    for enc in ('utf-8-sig','utf-16','cp932'):
        try: return [x for x in re.split(r'[\s,;]+', path.read_text(encoding=enc).strip()) if x]
        except UnicodeError: pass
    raise ValueError(f'文字コード不明: {path}')

def make_score(pitches,durations,bpm,rate):
    if not pitches or len(pitches)!=len(durations): raise ValueError('音高・音長の要素数が不一致')
    pause=lambda n: dict(key=None,frame_length=n,lyric='')
    notes=[pause(max(1,round(rate*.2)))]; txt=[]; elapsed=Fraction(0); last=0
    for p,d in zip(pitches,durations):
        dur=Fraction(d).limit_denominator(10000)
        if dur<=0: raise ValueError(f'不正な音長: {d}')
        elapsed+=dur; end=round(float(elapsed)*60/bpm*rate); frames=end-last; last=end
        if frames<1: raise ValueError(f'音符が短すぎます: {p} {d}')
        if p.lower() in ('rest','z','r'):
            notes.append(pause(frames)); txt.append('z'+str(dur)); continue
        m=re.fullmatch(r'([A-Ga-g])([#b♯♭]*)(-?\d+)',p)
        if not m: raise ValueError(f'未対応の音高: {p}')
        letter,acc,octave=m.groups(); octave=int(octave); letter=letter.upper()
        shift=sum(1 if a in '#♯' else -1 for a in acc)
        key=12*(octave+1)+dict(C=0,D=2,E=4,F=5,G=7,A=9,B=11)[letter]+shift
        if not 0<=key<=127: raise ValueError(f'MIDI音高範囲外: {p}')
        notes.append(dict(key=key,frame_length=frames,lyric='フ'))
        abc=letter+','*(4-octave) if octave<=4 else letter.lower()+"'"*(octave-5)
        txt.append('ふ'+('^'*shift if shift>=0 else '_'*(-shift))+abc+str(dur))
    notes.append(pause(max(1,round(rate*.2))))
    return {'notes':notes}, ' '.join(txt)+'\n'

def api(path,body=None,speaker=None):
    r=requests.request('GET' if body is None else 'POST',BASE+path,json=body,params={} if speaker is None else {'speaker':speaker},timeout=(10,600))
    if not r.ok: raise ValueError(f'{path}: HTTP {r.status_code}: {r.text[:1000]}')
    return r.content if path=='/frame_synthesis' else r.json()

def voice_ids(voice,singers):
    styles=[(s['name'],t) for s in singers for t in s['styles']]
    dec=[(n,t) for n,t in styles if t.get('type') in ('frame_decode','sing')]
    chosen=[t for n,t in dec if norm(voice) in {norm(n+'-'+t['name']),norm(n+'-'+t['name']+'ハミング'),norm(n+'-'+t['name']+'（ハミング）'),str(t['id'])}]
    if len(chosen)!=1: raise ValueError('声を特定できません。利用可能な声:\n'+'\n'.join(f'{n}-{t["name"]} ({t["id"]})' for n,t in dec))
    teachers=[t for _,t in styles if t.get('type') in ('singing_teacher','sing')]
    teacher=next((t for t in teachers if t['id']==6000),None)
    if teacher is None: raise ValueError('歌唱教師モデル (ID 6000) がありません')
    return teacher['id'],chosen[0]['id']

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('title'); p.add_argument('voice'); p.add_argument('tempo',type=float)
    p.add_argument('--data',type=Path,default=ROOT/'JSMel'); p.add_argument('--out',type=Path,default=ROOT/'outputs')
    a=p.parse_args()
    try:
        if not math.isfinite(a.tempo) or a.tempo<=0: raise ValueError('BPMは正の有限数にしてください')
        pitches,records=catalog(a.data); sid=select(a.title,pitches,records)
        print(f'楽曲ID: {sid}',flush=True)
        teacher,singer=voice_ids(a.voice,api('/singers'))
        rate=api('/engine_manifest')['frame_rate']
        score,txt=make_score(*(tokens(x) for x in pitches[sid]),a.tempo,rate)
        stem=re.sub(r'[/\\:\x00-\x1f]','_',f'{a.title}_{sid}_{a.voice}_{a.tempo:g}bpm')
        a.out.mkdir(parents=True,exist_ok=True)
        (a.out/(stem+'.txt')).write_text(txt,encoding='utf-8')
        query=api('/sing_frame_audio_query',score,teacher)
        wav=api('/frame_synthesis',query,singer)
        if not wav.startswith(b'RIFF'): raise ValueError('WAV形式ではない応答')
        path=a.out/(stem+'.wav'); path.write_bytes(wav); print(path)
    except (OSError,ValueError,KeyError,requests.RequestException) as e: p.exit(1,f'Error: {e}\n')

if __name__=='__main__': main()
