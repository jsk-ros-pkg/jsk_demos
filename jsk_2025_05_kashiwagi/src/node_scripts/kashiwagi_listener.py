#!/usr/bin/env python3
import rospy
import actionlib
import random
import sys, os, rospkg
import glob
from speech_recognition_msgs.msg import SpeechRecognitionCandidates
from std_msgs.msg import String
from jsk_2025_05_kashiwagi.srv import SetKashiwagiState
from sound_play.msg import SoundRequestAction, SoundRequestGoal, SoundRequest
from sound_play.libsoundplay import SoundClient

# ここから追加 import --------------------
import json
import threading
from datetime import datetime
import os
# ここまで追加 --------------------------
import jsmel_singer
from song_guesser import LOAD_TIMEOUT, guess_song
from song_selector import (find_requested_song, has_hint, is_random_request, is_requested,
                           load_jsmel_songs, load_songs)

# VOICEVOX が読み間違えやすい曲名の読み
SPOKEN_TITLES = {
    "lulu": "るる",
    "好きすぎて滅": "すきすぎてめつ",
    "赤鼻のトナカイ": "あかはなのトナカイ",
    "鳩": "はと",
    "千本桜": "せんぼんざくら",
    "Happy birthday to you": "ハッピーバースデー",
    "しょうじょう寺のたぬきばやし": "しょうじょうじのたぬきばやし",
    "あんた方何処さ": "あんたがたどこさ",
    "大きな古時計": "おおきなふるどけい",
}

# 「笑って」と言われたら笑う状態. 笑っている間は <mode>:laugh になり, 笑い終わったら元の状態に戻る
LAUGH_REQUEST_STATES = ["daily:normal", "talking_game:listening_turn", "katakanashi:playing", "shiritori:listening_turn",
                        "propose_game:playing", "atekko:theme_waiting", "atekko:hint_waiting", "atekko:ready_to_speak",
                        "move:staying"]


class Listener:
    def __init__(self):
        rospy.init_node("kashiwagi_listener")
        rospy.sleep(1.0)

        self.cur_kashiwagi_state = "unknown"
        self.path_to_pkg = os.path.join(rospkg.RosPack().get_path("jsk_2025_05_kashiwagi"),)

        self.sub_speech = rospy.Subscriber("/speech_to_text", SpeechRecognitionCandidates, self.speech_callback, queue_size=1)
        self.sub_state = rospy.Subscriber("/kashiwagi_state", String, self.state_callback, queue_size=1)
        self.set_state_srv = rospy.ServiceProxy('/set_kashiwagi_state', SetKashiwagiState)
        self.client = actionlib.SimpleActionClient('/robotsound_jp', SoundRequestAction)
        self.client.wait_for_server()
        self.sound_file = None
        self.after_speech_req_state = None
        self.during_speech_req_state = None
        self.is_updated = False
        threading.Thread(target=self.warm_up_song_llm, daemon=True).start()
        rospy.loginfo("Launching listener node ....")
        rospy.spin()

    def _done_cb(self, state, result):
        rospy.loginfo("Speech finished!")
        self.is_updated = False
        if self.after_speech_req_state != None:
            try:
                resp = self.set_state_srv(self.after_speech_req_state)
                rospy.loginfo(f"State updated: {resp.message}" if resp.success else f"State update failed: {resp.message}")
            except rospy.ServiceException as e:
                rospy.logerr(f"Service call failed: {e}")

    def _feedback_cb(self, state):
        if self.is_updated == False and self.during_speech_req_state != None:
            try:
                resp = self.set_state_srv(self.during_speech_req_state)
                rospy.loginfo(f"State updated: {resp.message}" if resp.success else f"State update failed: {resp.message}")
                self.is_updated = True
            except rospy.ServiceException as e:
                rospy.logerr(f"Service call failed: {e}")
                
    
    def play_sound_file(self, file_path):
        goal = SoundRequestGoal()
        goal.sound_request.sound = SoundRequest.PLAY_FILE  # ファイル再生モード
        goal.sound_request.command = SoundRequest.PLAY_ONCE  # 一回だけ再生
        goal.sound_request.arg = file_path  # 再生する wav ファイルのパス
        goal.sound_request.volume = 1.0     # 音量（0.0〜1.0）

        rospy.loginfo(f"Playing: {file_path}")
        self.client.send_goal(goal,
                              done_cb=self._done_cb,
                              feedback_cb=self._feedback_cb)
        rate = rospy.Rate(10)
        while not self.client.wait_for_result(timeout=rospy.Duration(0.1)):
            rate.sleep()
        rospy.loginfo("Playback finished.")

    def state_callback(self, msg):
        self.cur_kashiwagi_state = msg.data

    def is_mentioned(self, spoken_word, word_list):
        if any(word in spoken_word for word in word_list):
            return True
        else:
            return False

    def set_state(self, new_state):
        try:
            self.set_state_srv(new_state)
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")

    def load_all_songs(self):
        """(録音済みの曲, JSMel の曲). 毎回読み込むので、曲を追加しても再起動は不要."""
        sing_dir = f"{self.path_to_pkg}/src/node_scripts/sing"
        songs = load_songs(f"{sing_dir}/my_songs/my_songs.json")
        return songs, load_jsmel_songs(f"{sing_dir}/jsmel_songs.json", songs)

    @staticmethod
    def llm_candidates(songs, jsmel_songs):
        """有名でない JSMel の曲は候補が増えすぎるので、別名を登録した曲だけを渡す."""
        return songs + [s for s in jsmel_songs if s["readings"]]

    def warm_up_song_llm(self):
        """LLM の読み込みは遅いので、最初のリクエストより前に済ませる."""
        try:
            guess_song("歌って", self.llm_candidates(*self.load_all_songs()), timeout=LOAD_TIMEOUT)
            rospy.loginfo("Song LLM is ready")
        except Exception as e:
            rospy.logerr(f"Song LLM is not available: {e}")

    def find_song(self, spoken_word):
        """(曲, 歌う前のせりふ) を返す. 歌のリクエストでなければ (None, None).

        曲名がはっきりしていればすぐ決め、あいまいなら LLM に推測させる.
        """
        try:
            songs, jsmel_songs = self.load_all_songs()
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
            rospy.logerr(f"Failed to load songs: {e}")
            return None, None

        song, is_sure = find_requested_song(spoken_word, songs, jsmel_songs)
        if is_sure:
            return song, None

        in_singing_mode = self.cur_kashiwagi_state.startswith("singing:")
        if has_hint(spoken_word):
            if is_requested(spoken_word):
                self.set_state("singing:thinking_turn")
            try:
                action, guessed, requested = guess_song(spoken_word, self.llm_candidates(songs, jsmel_songs))
                rospy.loginfo(f"Song guess: {spoken_word} -> {action}, {requested}, {guessed and guessed['title']}")
                if action == "unknown":
                    # 候補に渡していない JSMel の曲なら歌える
                    exact, is_sure = find_requested_song(requested, songs, jsmel_songs)
                    if is_sure:
                        return exact, None
                if action == "none":
                    song = None
                else:
                    title = SPOKEN_TITLES.get(guessed["title"], guessed["title"])
                    return guessed, {"unknown": ["うーん、まだその曲知らないかも。", f"代わりに、{title}、歌うね。"],
                                     "mood": [f"じゃあ、{title}、歌うね。"]}.get(action)
            except Exception as e:  # 通信エラーなどでは、これまでどおり言葉の一致で選ぶ
                rospy.logerr(f"Failed to guess song: {e}")

        if song is None and in_singing_mode and is_random_request(spoken_word):
            song = random.choice(songs) if songs else None
        return song, None

    def prepare_song(self, song):
        """再生するファイルのパスを返す. JSMel の曲は、なければ VOICEVOX で作る."""
        if "jsmel_id" not in song:
            return song["path"]
        rospy.loginfo(f"JSMel song: {song['title']} ({song['jsmel_id']})")
        if not jsmel_singer.wav_path(song["jsmel_id"]).is_file():
            # 合成に10秒ほどかかる. 考え中の声は kashiwagi_speaker が出す
            self.set_state("singing:thinking_turn")
        try:
            return jsmel_singer.synthesize(song["jsmel_id"])
        except Exception as e:  # エンジン停止などで listener ごと止めない
            rospy.logerr(f"Failed to synthesize {song['title']}: {e}")
            return None

    def say(self, text):
        try:
            speech_file = jsmel_singer.speak(text)
        except Exception as e:  # せりふが作れなくても歌う
            rospy.logerr(f"Failed to speak: {e}")
            return
        self.set_state("singing:speaking_turn")
        self.during_speech_req_state = None
        self.after_speech_req_state = None
        self.play_sound_file(speech_file)

    def start_song(self, song, announcement=None):
        """歌い終わったら singing:listening_turn に戻り、次の曲名を待つ."""
        announcement = announcement or []
        for text in announcement[:-1]:
            self.say(text)
        self.sound_file = self.prepare_song(song)
        if self.sound_file:
            for text in announcement[-1:]:
                self.say(text)
            self.during_speech_req_state = "singing:singing"
            # 考え中の声が歌に重ならないよう、再生前に状態を変える
            self.set_state("singing:singing")
        else:
            self.during_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_hmm.wav"
        self.after_speech_req_state = "singing:listening_turn"

    # ここから追加: state & spoken_word ログ関数 --------------------
    def log_state_and_speech(self, state_str, spoken_word):
        """
        現在の state と、そのときの spoken_word を JSON Lines 形式で保存する。
        デフォルト保存先: ~/kashiwagi_speech_state_log.jsonl
        パラメータ ~log_path で上書き可能。
        """
        log_path_default = os.path.expanduser(f"{self.path_to_pkg}/src/node_scripts/kashiwagi_speech_state_log.jsonl")
        log_path = rospy.get_param("~log_path", log_path_default)

        entry = {
            "timestamp": datetime.now().isoformat(),
            "state": state_str,
            "spoken_word": spoken_word
        }

        try:
            # 1行1JSONで追記
            with open(log_path, "a", encoding="utf-8") as f:
                f.write(json.dumps(entry, ensure_ascii=False) + "\n")
        except IOError as e:
            rospy.logerr("Failed to write log file: %s", e)
    # ここまで追加 -------------------------------------------------

    def speech_callback(self, msg):
        rospy.loginfo(msg.transcript[0])
        spoken_word = msg.transcript[0]
        print(spoken_word)
        # 「いいよ」の直後に曲名を言われることも多いので、starting でも受け付ける
        is_singing_mode = self.cur_kashiwagi_state in ["singing:starting", "singing:listening_turn", "singing:happy"]
        is_thanks = self.is_mentioned(spoken_word, ["ありがとう", "ありがと"])
        is_sing_request = (self.cur_kashiwagi_state == "daily:normal" and not is_thanks
                           and self.is_mentioned(spoken_word, ["歌って", "うたって", "歌おう", "歌を聞", "歌を聴", "歌聞", "歌聴"]))
        is_end = (is_singing_mode and not self.is_mentioned(spoken_word, ["歌って", "うたって"])
                  and (self.is_mentioned(spoken_word, ["おわり", "終わり", "おしまい"])
                       or (self.is_mentioned(spoken_word, ["さようなら", "さよなら", "またね", "バイバイ", "ばいばい"])
                           and not self.is_mentioned(spoken_word, ["歌"]))))
        song, announcement = None, None
        # 挨拶や感想には、LLM を待たずにすぐ返事をする
        is_greeting = (self.is_mentioned(spoken_word, ["かわいい", "可愛い", "すごい", "上手", "じょうず", "人気", "こんにち", "おはよう", "やっほー", "ヤッホー"])
                       and not self.is_mentioned(spoken_word, ["歌って", "うたって", "がいい", "聞きたい", "聴きたい", "お願い"]))
        if (is_sing_request or is_singing_mode) and not (is_thanks or is_end or is_greeting):
            song, announcement = self.find_song(spoken_word)
            if song is None and is_singing_mode:
                self.set_state("singing:listening_turn")  # 考え中のままにしない

        if self.cur_kashiwagi_state == "idle" and self.is_mentioned(spoken_word, ["おはよう", "起きて", "おきて", "掟", "起き", "柏木さん", "柏", "柏木", "押上", "押上さん", "西脇", "芦屋駅", "ピッピ"]):
            self.during_speech_req_state = "daily:waking_up"
            self.after_speech_req_state = None
            self.sound_file= f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"
            
        # elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["自己紹介", "自己", "事故"]):
        #     self.during_speech_req_state = "daily:introduction"
        #     self.after_speech_req_state = "daily:happy"
        #     self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_self_introduction_4.wav"

        # elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["今日の予定"]):
        #     self.during_speech_req_state = "daily:introduction"
        #     self.after_speech_req_state = "daily:happy"
        #     self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yotei_12_10.wav"
            
############ singing モード
        # 「また歌って」「歌って、お願い」などが挨拶と判定されないよう、daily の挨拶より先に見る
        elif is_sing_request and song:
            self.start_song(song, announcement)

        elif is_sing_request:
            self.during_speech_req_state = "singing:starting"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_singing_start.wav"

        elif is_end and self.is_mentioned(spoken_word, ["おわり", "終わり", "おしまい"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_tanoshikattane.wav"

        elif is_end:
            self.during_speech_req_state = "daily:goodbye"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_matane.wav"

        elif is_singing_mode and song:
            self.start_song(song, announcement)

        elif is_singing_mode and is_thanks:
            self.during_speech_req_state = "singing:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_arigato.wav"

        elif is_singing_mode and self.is_mentioned(spoken_word, ["かわいい", "可愛い", "すごい", "上手", "じょうず", "人気"]):
            self.during_speech_req_state = "singing:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ehehe.wav"

        elif is_singing_mode and self.is_mentioned(spoken_word, ["こんにちは", "こんにち"]):
            self.during_speech_req_state = "singing:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_konnichiwa.wav"

        elif is_singing_mode and self.is_mentioned(spoken_word, ["おはよう"]):
            self.during_speech_req_state = "singing:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"

        elif is_singing_mode and self.is_mentioned(spoken_word, ["やっほー", "ヤッホー"]):
            self.during_speech_req_state = "singing:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yahho.wav"

        elif is_singing_mode and self.is_mentioned(spoken_word, ["柏木さん", "柏", "柏木", "押上", "押上さん", "西脇さん", "西脇", "芦屋駅", "うさぎさん"]):
            self.during_speech_req_state = "singing:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yonda.wav"

        elif is_singing_mode and self.is_mentioned(spoken_word, ["ピッピ"]):
            self.during_speech_req_state = "singing:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_pippidayo.wav"

############ 「笑って」と言われたら笑う
        elif self.cur_kashiwagi_state in LAUGH_REQUEST_STATES and self.is_mentioned(spoken_word, ["笑って", "わらって"]):
            laughter_files = glob.glob(f"{self.path_to_pkg}/data/kashiwagi_laughter_*.wav")
            if laughter_files:
                self.during_speech_req_state = self.cur_kashiwagi_state.split(":")[0] + ":laugh"
                self.after_speech_req_state = self.cur_kashiwagi_state
                self.sound_file = random.choice(laughter_files)
            else:
                self.during_speech_req_state = None
                self.after_speech_req_state = None
                self.sound_file = None

############ daily モード
        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["さようなら", "さよなら", "またね", "また", "さよう", "バイバイ", "ばいばい"]):
            self.during_speech_req_state = "daily:goodbye"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_matane.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["ありがとう", "ありがと"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_arigato.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["かわいい", "可愛い"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ehehe.wav"
            
        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["こんにちは", "こんにち"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_konnichiwa.wav"
            
        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["おはよう"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"
            
        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["遊", "遊ぼ", "遊ぼう"]):
            self.during_speech_req_state = "talking_game:starting"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_iiyo.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["カタカナ"]):
            self.during_speech_req_state = "katakanashi:starting"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_iiyo.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["しりとり"]):
            self.during_speech_req_state = "shiritori:starting"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_iiyo.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["プロポーズ"]):
            self.during_speech_req_state = "propose_game:starting"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_iiyo.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["おしゃべり", "お喋り"]):
            self.during_speech_req_state = "free_talk:starting"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_iiyo.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["アペック", "あ、てっこ", "かけっこ", "ま てっこ", "あべっこ", "あ、ぺっこ"]):
            self.during_speech_req_state = "atekko:starting"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_iiyo.wav"

        elif self.cur_kashiwagi_state in ["free_talk:listening_turn","free_talk:thinking_turn", "free_talk:speaking_turn"] and self.is_mentioned(spoken_word, ["おわり", "終わり", "ありがとう"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_tanoshikattane.wav"
            
        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["宜しく", "よろしく", "お願い"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yoroshiku.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["すごい", "人気"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_sorehododemo.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["やっほー", "ヤッホー"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yahho.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["疲れた", "お疲れ様", "お疲れ"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_otsukare.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["元気ですか"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_genki.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["これ見て"]):
            self.during_speech_req_state = "daily:normal"
            self.after_speech_req_state = "looking:thinking"
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_fumufumu.wav"

        # elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["金額", "見学"]):
        #     self.during_speech_req_state = "daily:happy"
        #     self.after_speech_req_state = None
        #     self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_kitekuretano.wav"

#################
        elif self.cur_kashiwagi_state == "talking_game:listening_turn" and self.is_mentioned(spoken_word, ["こんにちは", "こんにち"]):
            self.during_speech_req_state = "talking_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_konnichiwa.wav"
            
        elif self.cur_kashiwagi_state == "talking_game:listening_turn" and self.is_mentioned(spoken_word, ["かわいい", "可愛い", "すごい", "人気"]):
            self.during_speech_req_state = "talking_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ehehe.wav"

        elif self.cur_kashiwagi_state == "talking_game:listening_turn" and self.is_mentioned(spoken_word, ["おはよう"]):
            self.during_speech_req_state = "talking_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"
            
        elif self.cur_kashiwagi_state in ["talking_game:listening_turn","talking_game:thinking_turn", "talking_game:speaking_turn"] and self.is_mentioned(spoken_word, ["おわり", "終わり", "ありがとう"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_tanoshikattane.wav"

        elif self.cur_kashiwagi_state == "talking_game:listening_turn" and self.is_mentioned(spoken_word, ["やっほー", "ヤッホー"]):
            self.during_speech_req_state = "talking_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yahho.wav"
        
############
        elif self.cur_kashiwagi_state == "katakanashi:playing" and self.is_mentioned(spoken_word, ["こんにちは", "こんにち"]):
            self.during_speech_req_state = "katakanashi:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_konnichiwa.wav"
            
        elif self.cur_kashiwagi_state == "katakanashi:playing" and self.is_mentioned(spoken_word, ["かわいい", "可愛い"]):
            self.during_speech_req_state = "katakanashi:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ehehe.wav"

        elif self.cur_kashiwagi_state == "katakanashi:playing" and self.is_mentioned(spoken_word, ["おはよう"]):
            self.during_speech_req_state = "katakanashi:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"
            
        elif self.cur_kashiwagi_state in ["katakanashi:playing", "katakanashi:thinking_turn", "katakanashi:speaking_turn"] and self.is_mentioned(spoken_word, ["おわり", "終わり"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_tanoshikattane.wav"

        elif self.cur_kashiwagi_state == "katakanashi:playing" and self.is_mentioned(spoken_word, ["ありがとう", "ありがと"]):
            self.during_speech_req_state = "katakanashi:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_arigato.wav"

        elif self.cur_kashiwagi_state == "katakanashi:playing" and self.is_mentioned(spoken_word, ["やっほー", "ヤッホー"]):
            self.during_speech_req_state = "katakanashi:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yahho.wav"

###########

###########
        elif self.cur_kashiwagi_state == "shiritori:listening_turn" and self.is_mentioned(spoken_word, ["こんにちは", "こんにち"]):
            self.during_speech_req_state = "shiritori:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_konnichiwa.wav"
            
        elif self.cur_kashiwagi_state == "shiritori:listening_turn" and self.is_mentioned(spoken_word, ["かわいい", "可愛い"]):
            self.during_speech_req_state = "shiritori:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ehehe.wav"

        elif self.cur_kashiwagi_state == "shiritori:listening_turn" and self.is_mentioned(spoken_word, ["おはよう"]):
            self.during_speech_req_state = "shiritori:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"
            
        elif self.cur_kashiwagi_state in ["shiritori:listening_turn", "shiritori:thinking_turn", "shiritori:speaking_turn"] and self.is_mentioned(spoken_word, ["おわり", "終わり"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_tanoshikattane.wav"
            with open(f"{self.path_to_pkg}/src/node_scripts/latest_shiritori_reply.txt", "w", encoding="utf-8") as f:
                f.write("")

        elif self.cur_kashiwagi_state == "shiritori:listening_turn" and self.is_mentioned(spoken_word, ["ありがとう", "ありがと"]):
            self.during_speech_req_state = "shiritori:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_arigato.wav"

        elif self.cur_kashiwagi_state == "shiritori:listening_turn" and self.is_mentioned(spoken_word, ["やっほー", "ヤッホー"]):
            self.during_speech_req_state = "shiritori:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yahho.wav"
            
###########            
        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["おやすみ", "おやす"]):
            self.during_speech_req_state = "idle"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_oyasumi.wav"

        elif self.cur_kashiwagi_state in ["daily:normal"] and self.is_mentioned(spoken_word, ["おいで", "こっち", "来て", "家に"]):
            self.during_speech_req_state = None
            self.after_speech_req_state = "move:finding_person"
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_darekayonda.wav"

        elif self.cur_kashiwagi_state == "move:approaching_person" and self.is_mentioned(spoken_word, ["危", "落ち", "止"]):
            self.during_speech_req_state = "move:surprised"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_bikkuri.wav"

        elif self.cur_kashiwagi_state in ["move:getting_lost", "move:staying"] and self.is_mentioned(spoken_word, ["おいで", "こっち", "来て", "家に", "柏木さん", "柏", "柏木", "押上", "押上さん", "西脇さん", "西脇", "芦屋駅"]):
            self.during_speech_req_state = None
            self.after_speech_req_state = "move:finding_person"
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_dokodaro.wav"

        elif self.cur_kashiwagi_state in ["move:getting_lost", "move:finding_person", "move:approaching_person", "move:staying"] and self.is_mentioned(spoken_word, ["ありがとう", "ありがと", "休んで", "終わり", "おわり"]):
            self.during_speech_req_state = None
            self.after_speech_req_state = "daily:happy"
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_tanoshikattane.wav"

        elif self.cur_kashiwagi_state == "move:staying" and self.is_mentioned(spoken_word, ["さようなら", "さよなら", "またね", "また", "さよう", "バイバイ", "ばいばい"]):
            self.during_speech_req_state = "daily:goodbye"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_matane.wav"

        elif self.cur_kashiwagi_state == "move:staying" and self.is_mentioned(spoken_word, ["ありがとう", "ありがと"]):
            self.during_speech_req_state = "move:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_arigato.wav"

        elif self.cur_kashiwagi_state == "move:staying" and self.is_mentioned(spoken_word, ["かわいい", "可愛い", "すごい", "人気"]):
            self.during_speech_req_state = "move:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ehehe.wav"
            
        elif self.cur_kashiwagi_state == "move:staying" and self.is_mentioned(spoken_word, ["こんにちは", "こんにち"]):
            self.during_speech_req_state = "move:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_konnichiwa.wav"
            
        elif self.cur_kashiwagi_state == "move:staying" and self.is_mentioned(spoken_word, ["おはよう"]):
            self.during_speech_req_state = "move:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"

        elif self.cur_kashiwagi_state == "move:staying" and self.is_mentioned(spoken_word, ["やっほー", "ヤッホー"]):
            self.during_speech_req_state = "move:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yahho.wav"

#####################

        elif self.cur_kashiwagi_state == "propose_game:ready_to_speak" and self.is_mentioned(spoken_word, ["柏木さんのプロポーズ"]):
            self.during_speech_req_state = "propose_game:speaking_turn"
            self.after_speech_req_state = None
            self.sound_file = None

        elif self.cur_kashiwagi_state == "propose_game:playing" and self.is_mentioned(spoken_word, ["こんにちは", "こんにち"]):
            self.during_speech_req_state = "propose_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_konnichiwa.wav"
            
        elif self.cur_kashiwagi_state == "propose_game:playing" and self.is_mentioned(spoken_word, ["かわいい", "可愛い"]):
            self.during_speech_req_state = "propose_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ehehe.wav"

        elif self.cur_kashiwagi_state == "propose_game:playing" and self.is_mentioned(spoken_word, ["おはよう"]):
            self.during_speech_req_state = "propose_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"
            
        elif self.cur_kashiwagi_state in ["propose_game:playing", "propose_game:speaking_turn", "propose_game:ready_to_speak", "propose_game:thinking_turn"] and self.is_mentioned(spoken_word, ["おわり", "終わり"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_tanoshikattane.wav"

        elif self.cur_kashiwagi_state == "propose_game:playing" and self.is_mentioned(spoken_word, ["ありがとう", "ありがと"]):
            self.during_speech_req_state = "propose_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_arigato.wav"

        elif self.cur_kashiwagi_state == "propose_game:playing" and self.is_mentioned(spoken_word, ["やっほー", "ヤッホー"]):
            self.during_speech_req_state = "propose_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yahho.wav"

######################

        elif self.cur_kashiwagi_state in ["atekko:theme_waiting", "atekko:hint_waiting", "atekko:ready_to_speak"] and self.is_mentioned(spoken_word, ["こんにちは", "こんにち"]):
            self.during_speech_req_state = "atekko:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_konnichiwa.wav"
            
        elif self.cur_kashiwagi_state in ["atekko:theme_waiting", "atekko:hint_waiting", "atekko:ready_to_speak"] and self.is_mentioned(spoken_word, ["かわいい", "可愛い"]):
            self.during_speech_req_state = "atekko:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ehehe.wav"

        elif self.cur_kashiwagi_state in ["atekko:theme_waiting", "atekko:hint_waiting", "atekko:ready_to_speak"] and self.is_mentioned(spoken_word, ["おはよう"]):
            self.during_speech_req_state = "atekko:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_ohayou.wav"
            
        elif self.cur_kashiwagi_state in ["atekko:theme_waiting", "atekko:hint_waiting", "atekko:ready_to_speak", "atekko:thinking_turn", "atekko:preparing_speech"] and self.is_mentioned(spoken_word, ["おわり", "終わり"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_tanoshikattane.wav"

        elif self.cur_kashiwagi_state in ["atekko:theme_waiting", "atekko:hint_waiting", "atekko:ready_to_speak"] and self.is_mentioned(spoken_word, ["ありがとう", "ありがと"]):
            self.during_speech_req_state = "atekko:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_arigato.wav"

        elif self.cur_kashiwagi_state in ["atekko:theme_waiting", "atekko:hint_waiting", "atekko:ready_to_speak"] and self.is_mentioned(spoken_word, ["やっほー", "ヤッホー"]):
            self.during_speech_req_state = "atekko:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yahho.wav"

######################

            
        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["声変えて", "違う声"]):
            self.during_speech_req_state = "daily:singing"
            self.after_speech_req_state = "daily:happy"
            songs = [
                f"{self.path_to_pkg}/data/kashiwagi_voice_change{i}.{ext}"
                for i in range(1, 7)
                for ext in ["wav", "mp3"]]
            self.sound_file = random.choice(songs)
        
        elif self.cur_kashiwagi_state == "talking_game:listening_turn" and self.is_mentioned(spoken_word, ["柏木さん", "柏", "柏木", "押上", "押上さん", "西脇さん", "西脇", "芦屋駅", "うさぎさん"]):
            self.during_speech_req_state = "talking_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yonda.wav"

        elif self.cur_kashiwagi_state == "katakanashi:playing" and self.is_mentioned(spoken_word, ["柏木さん", "柏", "柏木", "押上", "押上さん", "西脇さん", "西脇", "芦屋駅", "うさぎさん"]):
            self.during_speech_req_state = "katakanashi:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yonda.wav"

        elif self.cur_kashiwagi_state == "shiritori:listening_turn" and self.is_mentioned(spoken_word, ["柏木さん", "柏", "柏木", "押上", "押上さん", "西脇さん", "西脇", "芦屋駅", "うさぎさん"]):
            self.during_speech_req_state = "shiritori:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yonda.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["柏木さん", "柏", "柏木", "押上", "押上さん", "西脇さん", "西脇", "芦屋駅", "うさぎさん", "未来"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_yonda.wav"

        elif self.cur_kashiwagi_state == "talking_game:listening_turn" and self.is_mentioned(spoken_word, ["ピッピ"]):
            self.during_speech_req_state = "talking_game:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_pippidayo.wav"

        elif self.cur_kashiwagi_state == "katakanashi:playing" and self.is_mentioned(spoken_word, ["ピッピ"]):
            self.during_speech_req_state = "katakanashi:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_pippidayo.wav"

        elif self.cur_kashiwagi_state == "shiritori:listening_turn" and self.is_mentioned(spoken_word, ["ピッピ"]):
            self.during_speech_req_state = "shiritori:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_pippidayo.wav"

        elif self.cur_kashiwagi_state == "daily:normal" and self.is_mentioned(spoken_word, ["ピッピ"]):
            self.during_speech_req_state = "daily:happy"
            self.after_speech_req_state = None
            self.sound_file = f"{self.path_to_pkg}/data/kashiwagi_pippidayo.wav"
            
        else:
            self.during_speech_req_state = None
            self.after_speech_req_state = None
            self.sound_file = None

        if self.sound_file != None:
            print("playing")
            print(self.sound_file)
            self.play_sound_file(self.sound_file)
            # 現在の self.cur_kashiwagi_state と spoken_word を保存
            self.log_state_and_speech(self.cur_kashiwagi_state, spoken_word)

if __name__ == "__main__":
    try:
        Listener()
    except rospy.ROSInterruptException:
        pass
