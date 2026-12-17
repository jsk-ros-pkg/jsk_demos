#!/usr/bin/env python3
"""my_songs.json と jsmel_songs.json から、発話に合う曲を選ぶ（ROS 非依存）."""
import json
import os
import random
import re
import unicodedata

# 曲名と一緒に言われたら、長い発話でも曲のリクエストとみなす言葉
REQUEST_WORDS = ["歌", "うたって", "の曲", "聞きたい", "聴きたい", "聞かせて", "聴かせて", "がいい",
                 "お願い", "おねがい", "ください", "リクエスト"]
# 曲名がなくても、これらがあればランダムに選ぶ
RANDOM_WORDS = ["歌って", "うたって", "何でも", "なんでも", "おまかせ", "お任せ", "適当"]
# 柏木さんへの呼びかけ. 曲名の「うさぎ」と区別する
CALL_NAMES = ["うさぎさん"]
ARTIST_ALIASES = {
    "YOASOBI": ["夜遊び", "ヨアソビ"],
    "Mrs. GREEN APPLE": ["ミセス"],
    "backnumber": ["バックナンバー"],
    "黒うさP feat. 初音ミク": ["初音ミク"],
}
# 曲名を除いた残りがこれらだけなら、曲名がはっきり言われたとみなす（長い順に取り除く）
FILLER_WORDS = REQUEST_WORDS + RANDOM_WORDS + [
    "柏木さん", "押上さん", "西脇さん", "もう1回", "もう一回", "もう一度", "ほしい", "欲しい", "くれる", "くれない",
    "次は", "今度は", "また", "何か", "なにか", "なんか", "今", "じゃあ", "ねえ", "えっと", "して", "です",
    "って", "さん", "いい", "やつ", "曲", "の", "を", "が", "は", "も", "で", "て", "ね", "よ", "な", "か", "ー"]
# REQUEST_WORDS を含まない発話は、曲名などを除いた残りがこの文字数以下なら曲のリクエストとみなす
MAX_EXTRA_CHARS = 3
# 「花」「雨」のような短い JSMel の曲名は、
# それだけを言われたときか、後ろにこれらが続くときだけ曲名とみなす
SHORT_TITLE_CHARS = 2
SHORT_TITLE_SUFFIXES = ["の歌", "の曲", "のうた", "を歌", "って歌", "歌って", "うたって", "がいい",
                        "が聞きたい", "が聴きたい", "を聞かせて", "を聴かせて", "お願い", "をお願い"]
KATA_TO_HIRA = {c: c - 0x60 for c in range(ord("ァ"), ord("ヶ") + 1)}


def normalize(text):
    text = unicodedata.normalize("NFKC", text).casefold().translate(KATA_TO_HIRA)
    return re.sub(r"[\s、。，．,.!?・「」]+", "", text)


def load_songs(json_path):
    """音声ファイルが実在する曲だけを返す."""
    with open(json_path, encoding="utf-8") as f:
        data = json.load(f)
    song_dir = os.path.dirname(os.path.abspath(json_path))
    songs = []
    for title, info in data.items():
        path = os.path.join(song_dir, info["file"])
        if os.path.isfile(path):
            songs.append(dict(info, title=title, path=path))
    return songs


def load_jsmel_songs(json_path, songs):
    """JSMel の曲. 録音済みの songs にある曲は除く."""
    with open(json_path, encoding="utf-8") as f:
        data = json.load(f)
    recorded = {normalize(w) for s in songs for w in _title_words(s)}
    return [dict(info, jsmel_id=song_id) for song_id, info in data.items()
            if normalize(info["title"]) not in recorded]


def _title_words(song):
    return [song["title"]] + song.get("readings", [])


def _is_mentioned(word, text, song):
    if "jsmel_id" in song and len(word) <= SHORT_TITLE_CHARS:
        return text == word or any(word + suffix in text for suffix in SHORT_TITLE_SUFFIXES)
    return word in text


def _artist_words(song):
    artist = song.get("artist")
    return [artist] + ARTIST_ALIASES.get(artist, []) if artist else []


def _genre_words(song):
    return (song.get("genre") or "").split("・")


def _best_matches(text, songs, get_words):
    """最も長い語で一致した曲のリストを返す（「千本桜」を「桜」より優先）."""
    best, best_word = [], ""
    for song in songs:
        words = [w for w in map(normalize, get_words(song)) if w and _is_mentioned(w, text, song)]
        word = max(words, key=len, default="")
        if len(word) > len(best_word):
            best, best_word = [song], word
        elif word and len(word) == len(best_word):
            best.append(song)
    return best


def _clean(spoken_word):
    text = normalize(spoken_word)
    for name in CALL_NAMES:
        text = text.replace(name, "")
    return text


def remove_fillers(text):
    for word in sorted(map(normalize, FILLER_WORDS), key=len, reverse=True):
        text = text.replace(word, "")
    return text


def has_hint(spoken_word):
    """「歌って」「何か歌って」だけでなく、曲の手がかりになる言葉があるか."""
    return bool(remove_fillers(_clean(spoken_word)))


def is_requested(spoken_word):
    text = _clean(spoken_word)
    return any(w in text for w in REQUEST_WORDS)


def find_requested_song(spoken_word, songs, jsmel_songs=()):
    """曲名 > 歌手 > ジャンルの順に探し、(曲, 確実か) を返す. なければ (None, False).

    最も長く一致した曲を選び、同じ長さなら録音済みの曲を優先する.
    「雪の華」が「雪」に一致したように余分な言葉が残るときは、確実ではないとする.
    """
    text = _clean(spoken_word)
    for candidates, get_words in ((list(songs) + list(jsmel_songs), _title_words),
                                  (songs, _artist_words), (songs, _genre_words)):
        matches = _best_matches(text, candidates, get_words)
        if not matches:
            continue
        rest = text
        for word in sorted({normalize(w) for s in matches for w in get_words(s)}, key=len, reverse=True):
            rest = rest.replace(word, "")
        if is_requested(spoken_word) or len(rest) <= MAX_EXTRA_CHARS:
            song = random.choice([s for s in matches if "jsmel_id" not in s] or matches)
            return song, not remove_fillers(rest)
    return None, False


def is_random_request(spoken_word):
    text = _clean(spoken_word)
    return any(w in text for w in map(normalize, RANDOM_WORDS))
