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

## 環境構築

音源（`my_songs/` の mp3・wav）と JSMel のデータは、著作権や配布条件のためリポジトリに入っていません。

### 1. 録音済みの曲をダウンロードする

JSK の人は、[Google Drive のフォルダ](https://drive.google.com/drive/folders/1tResZlqayJv39ZyZa3Ft__fi7lW4hE3V?usp=sharing)から `my_songs/` の音源をダウンロードできます（アクセス権のある Google アカウントでのログインが必要です）。

ダウンロードした mp3・wav を、`my_songs/` の直下に置きます。著作権のある曲を含むので、JSK の外に公開・再配布しないでください。

```
sing/
└── my_songs/
    ├── my_songs.json            # リポジトリに入っている
    ├── kashiwagi_song_idle.mp3
    └── ...
```

音源がない曲は、自動的に歌う候補から外れます。15:55の時報でも `kashiwagi_song_nanatsunoko.mp3` を使うので、ないと時報の歌が流れません。

### 2. JSMel をダウンロードする

[JSMel](https://doi.org/10.17632/xhb9nkfwvh.4) は、現代の日本で広く知られている960曲の旋律を集めた、研究用のデータセットです（松永理恵ほか、2026年）。歌詞と伴奏は含まれません。

- 公開されているのは、全960曲の曲名などの一覧と、著作権が切れた曲（パブリックドメイン）の旋律です。このシステムではそのうち546曲を使います。
- それ以外の曲の旋律は、研究者が申請して契約を結ばないと使えません。
- 1曲は2つのテキストファイルでできています。行が音符に対応します。

| ファイル | 内容 | 例 |
|---|---|---|
| `P_A002.txt` | 音の高さ。休符は `rest` | `A4`, `B4` |
| `D_A002.txt` | 音の長さ。4分音符が1 | `1.000`, `0.500` |

この README があるディレクトリ（`src/node_scripts/sing/`）で、次を実行します。

```bash
curl -L -o JSMel.zip "https://data.mendeley.com/public-api/zip/xhb9nkfwvh/download/4"
unzip -q JSMel.zip -d JSMel_tmp
mv JSMel_tmp/*/ JSMel
rmdir JSMel_tmp && rm JSMel.zip
```

ブラウザで[配布ページ](https://data.mendeley.com/datasets/xhb9nkfwvh/4)の「Download All」から取得しても同じです。その場合は、展開したフォルダの名前を `JSMel` に変えてここに置きます。次の形になれば完了です。

```
sing/
└── JSMel/
    ├── Metadata_JSMel.xlsx
    └── Public domain melodies/
        ├── A/
        │   ├── P_A002.txt
        │   ├── D_A002.txt
        │   └── ...
        └── ...
```

JSMel がないと、録音済みの曲しか歌えません。

### 3. VOICEVOX Engine を起動する

歌唱に対応した [VOICEVOX Engine](https://github.com/VOICEVOX/voicevox_engine) を使います。`talking_game-iory.launch` を使うときは自動で起動するので、この手順は不要です。

```bash
docker run --rm -p 127.0.0.1:50021:50021 voicevox/voicevox_engine:cpu-ubuntu20.04-latest
```

### 4. LLM を用意する

曲名の推測に、[Ollama](https://ollama.com) で動くローカル LLM を使います。

```bash
ollama pull gemma4:12b
```

### 5. 動作を確認する

```bash
# 浦島太郎（O009）を合成し、jsmel_wavs/ に保存する
python3 ../jsmel_singer.py O009
```

WAV ファイルのパスが表示されれば成功です。

### 設定

| 環境変数 | 既定値 | 内容 |
|---|---|---|
| `VOICEVOX_URL` | `http://127.0.0.1:50021` | VOICEVOX Engine の URL |
| `SONG_LLM_MODEL` | `ollama_chat/gemma4:12b` | 推測に使う LLM。`azure/<deployment>` にすると Azure を使う（発話が外部に送られる） |
| `LOCAL_LLM_URL` | `http://localhost:11434` | Ollama の URL |

## 歌声の作り方

歌詞つきの歌は、次のどちらかで作ります。

**Web で作る:** [WEB版VOICEVOX（歌唱）](https://www.voicevox.su-shiki.com/song)（非公式）で、ひらがなの歌詞から楽譜を作り、音の高さと長さを直して合成し、MP3 を保存します。操作は[使い方](https://webapp.wiki/projects/erlang/wiki/song)にあります。

**手元で作る:** 同じサイトの [tts.quest/abc 記法](https://webapp.wiki/projects/erlang/wiki/Abc-memo1)の一部に対応したスクリプトを使います。合成は手元の VOICEVOX Engine で行い、Web サイトには接続しません。

```bash
# song.txt から song.wav を作る（BPM 120）
python3 abc_notation_to_voicevox_song_wav.py song.txt ずんだもん-ノーマル 120
```

`song.txt` には「ひらがな + 音名 + 長さ」を空白で区切って書きます。`z` は休符です。

```
どC1 れD1 みE2 z1
```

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

## 出典と利用条件

### JSMel

[CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/) です。出典を示せば非営利で使えます。`jsmel_songs.json` と `song_list.md` は、JSMel の曲名一覧をもとに、曲の選別・別名の追加・分類をしたものです。

- データ: Matsunaga, R., Ishimoto, T., Hartono, P., & Abe, J. (2026). *JSMel: A Dataset of 960 Song Melodies Widely Shared in Contemporary Japan*. Mendeley Data, V4. https://doi.org/10.17632/xhb9nkfwvh.4
- 論文: Matsunaga, R., Ishimoto, T., Hartono, P., & Abe, J. (2026). JSMel: A dataset of 960 song melodies widely shared in contemporary Japan. *Data in Brief*, 66, 112869. https://doi.org/10.1016/j.dib.2026.112869

### VOICEVOX

音声は **VOICEVOX:ずんだもん** です。動画や展示などで使うときも、このクレジットを表示してください。

- [VOICEVOX ソフトウェア利用規約](https://voicevox.hiroshiba.jp/term/)
- [ずんだもん 音源利用規約](https://zunko.jp/con_ongen_kiyaku.html)

### 曲の著作権

合成した歌でも、もとの曲と歌詞の著作権は残ります。市販曲などの音源は、リポジトリに追加しないでください。
