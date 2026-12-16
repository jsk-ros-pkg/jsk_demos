# 柏木さんの歌

「歌って」と言うと歌モード（`singing`）に入り、曲名を言うと歌います。

- 録音済みの曲（`my_songs/`）は、すぐに歌います。
- 録音がない曲は、JSMel の旋律を VOICEVOX（ずんだもん）に歌わせます。歌詞はなく、「フ」のハミングです。
- 曲名があいまいなときは LLM が推測します。知らない曲なら「代わりに○○歌うね」と言って、近い雰囲気の曲を歌います。

歌える曲の一覧は [song_list.md](song_list.md) にあります（手動で作ったもので、自動では更新されません）。

## 会話の流れ

| 状態 | 内容 |
|---|---|
| `singing:starting` | 「歌って」と言われて歌モードに入った直後。5秒で曲名待ちになる（この間も曲名を受け付ける） |
| `singing:listening_turn` | 曲名を待っている |
| `singing:thinking_turn` | 曲を推測しているか、歌を合成している |
| `singing:speaking_turn` | 「代わりに○○歌うね」などと話している |
| `singing:singing` | 歌っている。終わると曲名待ちに戻る |
| `singing:happy` | 「ありがとう」「上手」などに返事をしている |

- 「おわり」「おしまい」「バイバイ」で歌モードを終わります。
- 「何でもいいよ」と言うと、録音済みの曲からランダムに歌います。
- 普段（`daily:normal`）に「きらきら星歌って」と曲名まで言うと、すぐに歌います。

## 曲の選び方

1. 曲名・読み方、歌手、ジャンルの順に、言葉が一致する曲を探します。余分な言葉が残らなければ、その曲に決めます。
2. 「虹 歌って」「くまさんに出会うやつ」のように決まらないときは、LLM に推測させます。
3. LLM が使えないときは、1 で見つかった曲か、ランダムな曲を歌います。

## 準備

次のものは著作権や配布条件のため、リポジトリに入っていません。

| 置き場所 | 内容 |
|---|---|
| `my_songs/*.mp3`, `*.wav` | 録音済みの曲。ない曲は自動的に候補から外れる |
| `JSMel/` | JSMel の `Metadata_JSMel.xlsx` と `Public domain melodies/`。ないと JSMel の曲は歌えない |

合成には VOICEVOX Engine（歌唱対応版）、推測には [Ollama](https://ollama.com) が必要です。

```bash
ollama pull gemma4:12b
```

| 環境変数 | 既定値 | 内容 |
|---|---|---|
| `VOICEVOX_URL` | `http://127.0.0.1:50021` | VOICEVOX Engine の URL |
| `SONG_LLM_MODEL` | `ollama_chat/gemma4:12b` | 推測に使う LLM。`azure/<deployment>` にすると Azure を使う（発話が外部に送られる） |
| `LOCAL_LLM_URL` | `http://localhost:11434` | Ollama の URL |

VLM（`vlm_vision_description_publisher.py`）と同時に動かすため、VLM の `num_ctx` は 4096 にしています。大きくするとメモリが足りなくなることがあります。

## 曲を追加する

音源を `my_songs/` に置き、`my_songs/my_songs.json` に書き足します。再起動は不要です。

```json
"曲名": {
  "file": "kashiwagi_song_xxx.mp3",
  "artist": "歌手（いなければ null）",
  "genre": "ジャンル（なければ null）",
  "readings": ["読み方", "別の呼び方"]
}
```

- `readings` は発話との部分一致に使うので、短すぎる言葉は避けてください。カタカナとひらがなの違いは区別しません。
- VOICEVOX が曲名を読み間違えるときは、`kashiwagi_listener.py` の `SPOKEN_TITLES` に読みを足します。

JSMel の曲に別名を付けるときは、`make_jsmel_index.py` の `ALIASES` に足して `jsmel_songs.json` を作り直します。別名のある曲だけが LLM の候補になります。

```bash
pip install openpyxl
python3 make_jsmel_index.py
```

JSMel の曲のテンポは全曲共通です（`jsmel_singer.py` の `BPM`）。変えると次に歌うときに合成し直します。

## ファイル

| ファイル | 内容 |
|---|---|
| `../kashiwagi_listener.py` | 会話の流れと再生 |
| `../song_selector.py` | 言葉の一致で曲を探す |
| `../song_guesser.py` | LLM で曲を推測する |
| `../jsmel_singer.py` | JSMel の曲とせりふを合成し、`jsmel_wavs/` に保存する |
| `my_songs/my_songs.json` | 録音済みの曲の対応表 |
| `jsmel_songs.json` | JSMel の曲名一覧（`make_jsmel_index.py` で作成） |
| `jsmel_to_abc_notation.py` | JSMel の曲を歌わせるコマンド。`jsmel_singer.py` からも使う |
| `abc_notation_to_voicevox_song_wav.py` | 歌詞つきの ABC 譜を歌わせるコマンド |

```bash
# 例: 浦島太郎（O009）を合成し、jsmel_wavs/ に保存する
python3 ../jsmel_singer.py O009
# 例: 歌詞つきの譜面 song.txt から song.wav を作る（BPM 120）
python3 abc_notation_to_voicevox_song_wav.py song.txt ずんだもん-ノーマル 120
```

## クレジットと注意

- 音声合成: VOICEVOX:ずんだもん。公開や配布をするときは、VOICEVOX とキャラクターの利用規約を確認してください。
- 旋律データ: JSMel（関連する登録: [10.5281/zenodo.18955594](https://doi.org/10.5281/zenodo.18955594)）。利用条件は入手元で確認してください。
- 市販曲などの音源は、リポジトリに追加しないでください。自分で合成した歌でも、曲や歌詞の著作権は残ります。
