"""AivisSpeech Engine client (VOICEVOX compatible HTTP API), with no extra dependency.

Environment variables (same roles as the voicevox package's VOICEVOX_*):
  AIVISSPEECH_TEXTTOSPEECH_URL     engine host                 (default: localhost)
  AIVISSPEECH_TEXTTOSPEECH_PORT    engine port                 (default: 10101)
  AIVISSPEECH_DEFAULT_SPEAKER_ID   style id or name prefix     (default: '' = first style)
  AIVISSPEECH_STARTUP_TIMEOUT      s to wait for the engine    (default: 600)
  AIVISSPEECH_TEXTTOSPEECH_TIMEOUT s to wait for one request   (default: 90)
  ROS_AIVISSPEECH_TEXTTOSPEECH_CACHE_ENABLED  cache wavs in ~/.ros/aivisspeech (default: true)

Style ids of AivisSpeech are signed 32-bit integers made from a hash, so they
can be large or negative (e.g. 888753760): see them with
`ros2 run aivisspeech list_speakers`.
"""

import hashlib
import http.client
import io
import json
import os
import tempfile
import time
import urllib.parse
import wave

import numpy as np


def _env_bool(name, default=True):
    value = os.environ.get(name)
    if value is None:
        return default
    return value.lower() in ('1', 'true', 'yes')


HOST = os.environ.get('AIVISSPEECH_TEXTTOSPEECH_URL', 'localhost')
PORT = int(os.environ.get('AIVISSPEECH_TEXTTOSPEECH_PORT', '10101'))
DEFAULT_SPEAKER = os.environ.get('AIVISSPEECH_DEFAULT_SPEAKER_ID', '')
STARTUP_TIMEOUT = float(os.environ.get('AIVISSPEECH_STARTUP_TIMEOUT', '600'))
REQUEST_TIMEOUT = float(os.environ.get('AIVISSPEECH_TEXTTOSPEECH_TIMEOUT', '90'))
RETRY_INTERVAL = 1.0
CACHE_ENABLED = _env_bool('ROS_AIVISSPEECH_TEXTTOSPEECH_CACHE_ENABLED', True)


def log(msg):
    print('[AivisSpeech][{:.3f}] {}'.format(time.time(), msg), flush=True)


def cache_dir():
    d = os.path.join(
        os.environ.get('ROS_HOME', os.path.join(os.path.expanduser('~'), '.ros')),
        'aivisspeech')
    os.makedirs(d, exist_ok=True)
    return d


class EngineError(RuntimeError):
    """The engine answered with an error (not retried)."""


def _request_once(method, path, body=None, headers=None):
    conn = http.client.HTTPConnection(HOST, PORT, timeout=REQUEST_TIMEOUT)
    try:
        conn.request(method, path, body=body, headers=headers or {})
        res = conn.getresponse()
        data = res.read()
    finally:
        conn.close()
    if res.status != 200:
        raise EngineError('HTTP {} for {}: {}'.format(
            res.status, path.split('?')[0], data[:300].decode('utf-8', 'replace')))
    return data


def request(method, path, body=None, headers=None):
    """HTTP request to the engine, waiting while it can not be reached
    (e.g. still starting up / downloading its models) for STARTUP_TIMEOUT s."""
    deadline = time.time() + STARTUP_TIMEOUT
    retry = 0
    while True:
        try:
            return _request_once(method, path, body, headers)
        except EngineError:
            raise
        except (http.client.HTTPException, OSError) as e:
            if time.time() >= deadline:
                raise
            if retry % 10 == 0:
                log('Waiting for AivisSpeech engine at {}:{}: {}'.format(HOST, PORT, e))
            retry += 1
            time.sleep(RETRY_INTERVAL)


# ------------------------------------------------------------------ speakers
_speakers = None


def fetch_speakers():
    """{style id (str): 'speaker-style'} in engine order (also cached to a file)."""
    speakers = {}
    for speaker in json.loads(request('GET', '/speakers').decode('utf-8')):
        for style in speaker['styles']:
            speakers[str(style['id'])] = '{}-{}'.format(speaker['name'], style['name'])
    with open(os.path.join(cache_dir(), 'speakers.json'), 'w', encoding='utf-8') as f:
        json.dump(speakers, f, ensure_ascii=False)
    return speakers


def get_speakers(refresh=False):
    global _speakers
    path = os.path.join(cache_dir(), 'speakers.json')
    # refetch at most once a minute (text2wave runs per utterance, and an
    # unknown name such as sound_play's voice_kal_diphone asks for a refresh)
    if refresh and os.path.exists(path) and time.time() - os.path.getmtime(path) < 60:
        refresh = False
    if refresh or _speakers is None:
        if not refresh and os.path.exists(path):
            with open(path, encoding='utf-8') as f:
                _speakers = json.load(f)
        else:
            log('Loading speakers from AivisSpeech engine')
            _speakers = fetch_speakers()
            for sid, name in _speakers.items():
                log('{} : {}'.format(sid, name))
    return _speakers


def _is_id(name):
    return name.lstrip('-').isdigit()


def get_speaker_id(speaker_name=None):
    """speaker_name: a style id, or (the beginning of) 'speaker-style'.
    '' / None / an unknown name (e.g. sound_play's voice_kal_diphone): the default."""
    name = str(speaker_name if speaker_name is not None else '').strip().lstrip('(').rstrip(')')
    if _is_id(name):
        return name
    for candidate in (name, str(DEFAULT_SPEAKER).strip()):
        if _is_id(candidate):
            return candidate
        if not candidate:
            continue
        for refresh in (False, True):  # a model may have been added since caching
            for sid, full_name in get_speakers(refresh).items():
                if full_name.startswith(candidate):
                    return sid
    # no default given: the first style of the engine
    return next(iter(get_speakers()))


# ------------------------------------------------------------------ synthesis
def synthesize_wav(text, speaker_id, sample_rate=None):
    """wav bytes of text, as the engine returns it (cached)."""
    cache_path = None
    if CACHE_ENABLED:
        key = [hashlib.md5(text.encode('utf-8')).hexdigest(), str(speaker_id)]
        if sample_rate is not None:
            key.append(str(sample_rate))
        cache_path = os.path.join(cache_dir(), '--'.join(key) + '.wav')
        if os.path.exists(cache_path):
            log('Using cached file ({}) for {}'.format(cache_path, text))
            with open(cache_path, 'rb') as f:
                return f.read()
    log('speak {} with ({})'.format(text, speaker_id))
    query = json.loads(request('POST', '/audio_query?' + urllib.parse.urlencode(
        {'text': text, 'speaker': speaker_id})).decode('utf-8'))
    if sample_rate is not None:
        query['outputSamplingRate'] = int(sample_rate)
        query['outputStereo'] = False
    wav = request('POST', '/synthesis?speaker={}'.format(speaker_id),
                  body=json.dumps(query).encode('utf-8'),
                  headers={'Content-Type': 'application/json'})
    if cache_path is not None:
        fd, tmp = tempfile.mkstemp(prefix='.tmp', suffix='.wav', dir=cache_dir())
        with os.fdopen(fd, 'wb') as f:
            f.write(wav)
        os.replace(tmp, cache_path)
    return wav


def wav_to_pcm(wav, sample_rate, volume=1.0):
    """mono S16LE PCM at sample_rate from wav bytes, scaled by volume.
    Done here as the engine may ignore outputSamplingRate / volumeScale."""
    with wave.open(io.BytesIO(wav), 'rb') as w:
        rate, channels, width = w.getframerate(), w.getnchannels(), w.getsampwidth()
        raw = w.readframes(w.getnframes())
    if width == 2:
        x = np.frombuffer(raw, dtype='<i2').astype(np.float32)
    elif width == 4:
        x = np.frombuffer(raw, dtype='<i4').astype(np.float32) / 65536.0
    else:
        raise ValueError('unsupported wav sample width {}'.format(width))
    if channels > 1:
        x = x.reshape(-1, channels).mean(axis=1)
    if rate != sample_rate and len(x) > 1:
        n = int(round(len(x) * sample_rate / float(rate)))
        x = np.interp(np.arange(n) * (rate / float(sample_rate)), np.arange(len(x)), x)
    x = np.clip(x * volume, -32768, 32767)
    return x.astype('<i2').tobytes()


def list_speakers_main():
    for sid, name in get_speakers(refresh=True).items():
        print('{} : {}'.format(sid, name))
