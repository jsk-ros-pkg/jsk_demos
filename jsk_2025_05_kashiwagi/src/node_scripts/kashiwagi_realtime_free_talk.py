#!/usr/bin/env python3
"""フリートークを OpenAI Realtime API (openai_ros の realtime.launch) で話す.

kashiwagi_free_talk.py (dspy) の代わりに使う (launch/free_talk_realtime.launch).

- 音声: エコーキャンセル後の音声 (~audio_in, /aec/output) を, free_talk:listening_turn の間だけ
  Realtime の入力 (~audio_out) に流す. それ以外の状態では流さない (止める前に少し無音を流して,
  Realtime の VAD に話の終わりを伝える).
- 状態: Realtime の様子を柏木さんの状態に写す.
    ユーザーの話が文字起こしされた (/realtime/input_transcript) -> free_talk:thinking_turn
    返答を話し始めた (/realtime/speaking True)                    -> free_talk:speaking_turn
    返答を話し終えた (/realtime/speaking False)                    -> free_talk:listening_turn
  返答は realtime.launch が VOICEVOX (/robotsound_jp) で話すので, 柏木さんの声はエコーキャンセルの
  参照に入る.
- フリートークを抜けたら (「おわり」など), 話している途中の返答を止める (/realtime/cancel).
"""
import threading

import rospy
from audio_common_msgs.msg import AudioData
from std_msgs.msg import Bool, Empty, String

from jsk_2025_05_kashiwagi.srv import SetKashiwagiState

LISTENING = "free_talk:listening_turn"
THINKING = "free_talk:thinking_turn"
SPEAKING = "free_talk:speaking_turn"


class RealtimeFreeTalk(object):
    def __init__(self):
        rospy.init_node("kashiwagi_realtime_free_talk")
        realtime_ns = rospy.get_param("~realtime_ns", "/realtime").rstrip("/")
        # 止めるときに流す無音の長さ (秒). Realtime の server VAD が話の終わりと判断できる長さ
        self.flush_sec = rospy.get_param("~flush_sec", 1.0)
        # thinking のまま返答が来なかったら listening に戻す (秒)
        self.thinking_timeout = rospy.get_param("~thinking_timeout", 15.0)

        self.lock = threading.Lock()
        self.state = "unknown"
        self.thinking_since = None
        self.flush_bytes = 0  # 止めた後に, あと何バイト無音を流すか
        self.bytes_per_sec = rospy.get_param("~sample_rate", 16000) * 2 * rospy.get_param("~channels", 1)

        self.set_state_srv = rospy.ServiceProxy("/set_kashiwagi_state", SetKashiwagiState)
        self.pub_audio = rospy.Publisher("~audio_out", AudioData, queue_size=32)
        self.pub_cancel = rospy.Publisher(realtime_ns + "/cancel", Empty, queue_size=1)
        rospy.Subscriber("/kashiwagi_state", String, self.on_state, queue_size=10)
        rospy.Subscriber("~audio_in", AudioData, self.on_audio, queue_size=64)
        rospy.Subscriber(realtime_ns + "/input_transcript", String, self.on_transcript, queue_size=10)
        rospy.Subscriber(realtime_ns + "/speaking", Bool, self.on_speaking, queue_size=10)
        rospy.Timer(rospy.Duration(1.0), self.on_timer)
        rospy.loginfo("realtime free talk: %s -> %s while %s",
                      rospy.resolve_name("~audio_in"), rospy.resolve_name("~audio_out"), LISTENING)

    @staticmethod
    def is_free_talk(state):
        return state.split(":")[0] == "free_talk"

    def set_state(self, new_state, only_from):
        """only_from の状態のときだけ new_state にする (「おわり」などで既に抜けていたら変えない)."""
        with self.lock:
            if self.state not in only_from:
                return
        try:
            resp = self.set_state_srv(new_state)
            if resp.success:
                rospy.loginfo("realtime free talk: %s", resp.message)
        except rospy.ServiceException as e:
            rospy.logerr("realtime free talk: failed to set %s: %s", new_state, e)

    def on_state(self, msg):
        with self.lock:
            prev, self.state = self.state, msg.data
            if prev == self.state:
                return
            if prev == LISTENING:
                self.flush_bytes = int(self.flush_sec * self.bytes_per_sec)
            self.thinking_since = rospy.get_time() if self.state == THINKING else None
        if self.is_free_talk(prev) and not self.is_free_talk(self.state):
            rospy.loginfo("realtime free talk: left free talk (%s), cancel the answer", self.state)
            self.pub_cancel.publish(Empty())

    def on_audio(self, msg):
        with self.lock:
            if self.state == LISTENING:
                self.pub_audio.publish(msg)
            elif self.flush_bytes > 0:
                self.flush_bytes -= len(msg.data)
                self.pub_audio.publish(AudioData(data=bytes(len(msg.data))))

    def on_transcript(self, msg):
        if msg.data.strip():
            self.set_state(THINKING, only_from=(LISTENING,))

    def on_speaking(self, msg):
        if msg.data:
            self.set_state(SPEAKING, only_from=(LISTENING, THINKING))
        else:
            self.set_state(LISTENING, only_from=(THINKING, SPEAKING))

    def on_timer(self, event):
        with self.lock:
            timed_out = (self.thinking_since is not None
                         and rospy.get_time() - self.thinking_since > self.thinking_timeout)
        if timed_out:
            rospy.logwarn("realtime free talk: no answer in %.0f s, back to listening", self.thinking_timeout)
            self.set_state(LISTENING, only_from=(THINKING,))


if __name__ == "__main__":
    RealtimeFreeTalk()
    rospy.spin()
