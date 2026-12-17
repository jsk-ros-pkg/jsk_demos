#!/usr/bin/env python3
"""あいまいな発話から、歌ってほしい曲を LLM で推測する（ROS 非依存）.

モデルは環境変数 SONG_LLM_MODEL で選ぶ.
  ollama_chat/<model>     例: ollama_chat/gemma4:12b（既定. ローカルで動く）
  azure/<deployment>      例: azure/gpt-5.4（速くて正確だが、発話を外部に送る）
"""
import json
import os

import requests

DEFAULT_MODEL = "ollama_chat/gemma4:12b"
TIMEOUT = 15
LOAD_TIMEOUT = 120  # 最初の読み込みには20秒以上かかる
PROMPT = """あなたは歌を歌うロボットの選曲係です。音声認識された発話から、相手が歌ってほしい曲を推測し、下の「歌える曲」から1つ選びます。

- requested: 相手が指名した曲の名前。音声認識の誤り・うろ覚え・歌詞・説明からも推測する。指名がなければ空文字。
- action:
  - known: 指名された曲そのものが、歌える曲にある。
  - unknown: 曲を指名しているが、歌える曲にない。名前や題材が似ているだけの別の曲は unknown。
    「チューリップ歌って」「海 歌って」のような名詞だけの発話も、曲名の指名とみなす。
  - mood: 曲は指名せず、「眠くなる歌」「サンタさんの歌」のように雰囲気や題材を頼んでいる。
  - none: 歌のリクエストではない会話。または「何か歌って」のように希望がない。
- index: known ならその曲の番号。unknown と mood なら、雰囲気・題材・ジャンル・年代が最も近い曲の番号。none なら -1。

JSONだけを答えてください。

歌える曲:
{songs}"""
SCHEMA = {
    "type": "object",
    "properties": {
        "requested": {"type": "string"},
        "action": {"type": "string", "enum": ["known", "unknown", "mood", "none"]},
        "index": {"type": "integer"},
    },
    "required": ["requested", "action", "index"],
    "additionalProperties": False,
}


def _ask_azure(deployment, messages, timeout):
    from openai import AzureOpenAI
    client = AzureOpenAI(api_key=os.environ["AZURE_OPENAI_KEY"],
                         azure_endpoint=os.environ["AZURE_OPENAI_ENDPOINT"],
                         api_version="2024-12-01-preview", timeout=timeout, max_retries=0)
    response = client.chat.completions.create(
        model=deployment, messages=messages, reasoning_effort="none",
        response_format={"type": "json_schema",
                         "json_schema": {"name": "song", "schema": SCHEMA, "strict": True}})
    return response.choices[0].message.content


def _ask_ollama(model, messages, timeout):
    url = os.getenv("LOCAL_LLM_URL", "http://localhost:11434")
    response = requests.post(f"{url}/api/chat", timeout=timeout, json={
        "model": model, "messages": messages, "format": SCHEMA, "stream": False, "think": False,
        "keep_alive": "12h", "options": {"temperature": 0, "num_ctx": 4096}})
    response.raise_for_status()
    return response.json()["message"]["content"]


def guess_song(spoken_word, songs, timeout=TIMEOUT):
    """(action, song, requested) を返す. none なら song は None. 通信エラーなどは例外になる."""
    titles = "\n".join(
        f"{i}: {s['title']}" + (f"（{s['artist']}）" if s.get("artist") else "") for i, s in enumerate(songs))
    messages = [{"role": "system", "content": PROMPT.format(songs=titles)},
                {"role": "user", "content": spoken_word}]
    provider, _, model = (os.getenv("SONG_LLM_MODEL") or DEFAULT_MODEL).partition("/")
    if provider == "azure":
        answer = _ask_azure(model, messages, timeout)
    elif provider in ("ollama", "ollama_chat"):
        answer = _ask_ollama(model, messages, timeout)
    else:
        raise ValueError(f"SONG_LLM_MODEL が不正です: {provider}")
    answer = json.loads(answer)
    if answer["action"] == "none" or answer["index"] == -1:
        return "none", None, ""
    if not 0 <= answer["index"] < len(songs):
        raise ValueError(f"LLM が範囲外の曲を選びました: {answer}")
    return answer["action"], songs[answer["index"]], answer["requested"]
