"""HayaKoe (https://github.com/LemonDouble/hayakoe) behind a small VOICEVOX compatible
HTTP API, so that the ROS side works like voicevox / aivisspeech.

Runs in the venv that has `hayakoe` (no ROS needed): see run_server.py / setup_venv.py.

  GET  /version
  GET  /speakers                      [{name, speaker_uuid, styles: [{id, name}]}]
  POST /audio_query?text=&speaker=    AudioQuery JSON (edit and send it to /synthesis)
  POST /synthesis?speaker=            body: AudioQuery -> audio/wav (mono S16LE)

AudioQuery fields used: text, speedScale (>1 faster, as VOICEVOX), pitchScale
(multiplier, 1.0 = as is), intonationScale, volumeScale, outputSamplingRate,
plus HayaKoe's styleWeight, sdpRatio, noise, noiseW.
Style id = crc32('speaker-style') & 0x7fffffff.
"""

import argparse
import io
import json
import os
import sys
import time
import urllib.parse
import wave
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

VERSION = '0.1.0'


def style_id(speaker, style):
    return zlib.crc32('{}-{}'.format(speaker, style).encode('utf-8')) & 0x7fffffff


class Engine:
    def __init__(self, speakers, device='cpu', cache_dir=None, cpu_threads=None):
        from hayakoe import TTS

        t = time.time()
        kwargs = {'cache_dir': cache_dir}
        if cpu_threads:
            kwargs['cpu_threads'] = cpu_threads
        tts = TTS(device=device, **kwargs)
        for name in speakers:
            tts.load(name)
        print('[hayakoe_server] downloading / loading {} on {} (first run downloads the '
              'models to {})'.format(speakers, device, cache_dir), flush=True)
        tts.prepare()
        self.tts = tts
        self.styles = {}  # id -> (speaker name, style name)
        self.speaker_list = []
        for name, speaker in tts.speakers.items():
            styles = []
            for style in speaker.styles:
                sid = style_id(name, style)
                self.styles[sid] = (name, style)
                styles.append({'id': sid, 'name': style})
            self.speaker_list.append({
                'name': name, 'speaker_uuid': name, 'styles': styles, 'version': VERSION})
        print('[hayakoe_server] ready in {:.1f}s'.format(time.time() - t), flush=True)
        for s in self.speaker_list:
            for st in s['styles']:
                print('[hayakoe_server] {} : {}-{}'.format(st['id'], s['name'], st['name']),
                      flush=True)

    def style(self, sid):
        try:
            return self.styles[int(sid)]
        except (KeyError, ValueError, TypeError):
            raise LookupError('unknown speaker (style id) {!r}'.format(sid))

    def audio_query(self, text, sid):
        name, _ = self.style(sid)
        return {
            'text': text, 'kana': text,
            'speedScale': 1.0, 'pitchScale': 1.0, 'intonationScale': 1.0,
            'volumeScale': 1.0, 'styleWeight': 1.0,
            'sdpRatio': 0.2, 'noise': 0.6, 'noiseW': 0.8,
            'outputSamplingRate': self.tts.speakers[name].sampling_rate,
            'outputStereo': False,
            'accent_phrases': [], 'prePhonemeLength': 0.0, 'postPhonemeLength': 0.0,
        }

    def synthesis(self, query, sid):
        name, style = self.style(sid)
        speaker = self.tts.speakers[name]
        speed = float(query.get('speedScale', 1.0)) or 1.0
        audio = speaker.generate(
            query.get('text') or query.get('kana') or '',
            style=style,
            speed=1.0 / speed,  # HayaKoe: length scale, VOICEVOX: speed
            pitch_scale=float(query.get('pitchScale', 1.0)) or 1.0,
            intonation_scale=float(query.get('intonationScale', 1.0)),
            style_weight=float(query.get('styleWeight', 1.0)),
            sdp_ratio=float(query.get('sdpRatio', 0.2)),
            noise=float(query.get('noise', 0.6)),
            noise_w=float(query.get('noiseW', 0.8)))
        x = audio.data.astype(np.float32)
        rate = int(query.get('outputSamplingRate') or audio.sr)
        if rate != audio.sr and len(x) > 1:
            n = int(round(len(x) * rate / float(audio.sr)))
            x = np.interp(np.arange(n) * (audio.sr / float(rate)), np.arange(len(x)), x)
        x = np.clip(x * float(query.get('volumeScale', 1.0)), -32768, 32767).astype('<i2')
        buf = io.BytesIO()
        with wave.open(buf, 'wb') as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(rate)
            w.writeframes(x.tobytes())
        return buf.getvalue()


def make_handler(engine):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):
            print('[hayakoe_server] ' + fmt % args, flush=True)

        def _send(self, status, body, ctype='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode('utf-8')
            self.send_response(status)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _parse(self):
            url = urllib.parse.urlparse(self.path)
            params = {k: v[-1] for k, v in urllib.parse.parse_qs(url.query).items()}
            n = int(self.headers.get('Content-Length') or 0)
            return url.path, params, self.rfile.read(n) if n else b''

        def do_GET(self):
            path, _, _ = self._parse()
            if path == '/version':
                self._send(200, VERSION)
            elif path == '/speakers':
                self._send(200, engine.speaker_list)
            else:
                self._send(404, {'detail': 'Not Found'})

        def do_POST(self):
            path, params, body = self._parse()
            try:
                if path == '/audio_query':
                    text = params.get('text')
                    if text is None:
                        text = body.decode('utf-8')
                    self._send(200, engine.audio_query(text, params.get('speaker')))
                elif path == '/synthesis':
                    query = json.loads(body.decode('utf-8')) if body else {}
                    self._send(200, engine.synthesis(query, params.get('speaker')), 'audio/wav')
                else:
                    self._send(404, {'detail': 'Not Found'})
            except LookupError as e:
                self._send(404, {'detail': str(e)})
            except Exception as e:
                self._send(500, {'detail': '{}: {}'.format(type(e).__name__, e)})

    return Handler


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=50022)
    parser.add_argument('--speakers', default='jvnv-F1-jp',
                        help='comma separated: jvnv-F1-jp, jvnv-F2-jp, jvnv-M1-jp, jvnv-M2-jp, '
                        'tsukuyomi_chan, amitaro_normal, ...')
    parser.add_argument('--device', default='cpu', help='cpu (ONNX) or cuda (needs torch)')
    parser.add_argument('--cpu_num_threads', type=int, default=0, help='0: physical cores')
    parser.add_argument('--cache_dir', default=os.environ.get(
        'HAYAKOE_CACHE', os.path.expanduser('~/.cache/hayakoe')))
    args = parser.parse_args(argv)
    speakers = [s.strip() for s in args.speakers.split(',') if s.strip()]
    engine = Engine(speakers, args.device, args.cache_dir, args.cpu_num_threads or None)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(engine))
    server.daemon_threads = True
    print('[hayakoe_server] listening on {}:{}'.format(args.host, args.port), flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    sys.exit(main())
