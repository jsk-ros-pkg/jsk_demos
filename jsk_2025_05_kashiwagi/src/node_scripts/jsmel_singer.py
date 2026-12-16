#!/usr/bin/env python3
"""JSMel の旋律を VOICEVOX に歌わせて WAV にする（ROS 非依存）."""
import hashlib
import os
import sys
from pathlib import Path

SING_DIR = Path(__file__).resolve().parent / "sing"
sys.path.insert(0, str(SING_DIR))
import requests  # noqa: E402
import jsmel_to_abc_notation as jsmel  # noqa: E402

VOICE = "ずんだもん-ノーマル"
SPEAKER_ID = 3  # 話し声の「ずんだもん-ノーマル」
BPM = 100  # JSMel にはテンポの情報がないため共通の値を使う
WAV_DIR = SING_DIR / "jsmel_wavs"


def wav_path(song_id):
    return WAV_DIR / f"{song_id}_{VOICE}_{BPM}bpm.wav"


def synthesize(song_id):
    """WAV のパスを返す. 一度作った曲は保存済みのものを使う."""
    path = wav_path(song_id)
    if path.is_file():
        return str(path)
    folder = SING_DIR / "JSMel" / "Public domain melodies" / song_id[0]
    pitches = jsmel.tokens(folder / f"P_{song_id}.txt")
    durations = jsmel.tokens(folder / f"D_{song_id}.txt")
    teacher, singer = jsmel.voice_ids(VOICE, jsmel.api("/singers"))
    rate = jsmel.api("/engine_manifest")["frame_rate"]
    score, _ = jsmel.make_score(pitches, durations, BPM, rate)
    query = jsmel.api("/sing_frame_audio_query", score, teacher)
    wav = jsmel.api("/frame_synthesis", query, singer)
    if not wav.startswith(b"RIFF"):
        raise ValueError("WAV形式ではない応答")
    return _save(path, wav)


def speak(text):
    """話し声の WAV のパスを返す. 一度作ったせりふは保存済みのものを使う."""
    path = WAV_DIR / f"speech_{hashlib.md5(text.encode()).hexdigest()[:12]}.wav"
    if path.is_file():
        return str(path)
    query = requests.post(f"{jsmel.BASE}/audio_query", params={"text": text, "speaker": SPEAKER_ID}, timeout=(3, 30))
    query.raise_for_status()
    wav = requests.post(f"{jsmel.BASE}/synthesis", params={"speaker": SPEAKER_ID}, json=query.json(), timeout=(3, 60))
    wav.raise_for_status()
    return _save(path, wav.content)


def _save(path, wav):
    WAV_DIR.mkdir(exist_ok=True)
    tmp = path.with_suffix(f".{os.getpid()}.tmp")  # 途中で止まっても壊れたWAVを残さない
    tmp.write_bytes(wav)
    os.replace(tmp, path)
    return str(path)


if __name__ == "__main__":
    print(synthesize(sys.argv[1]))
