#!/usr/bin/env python3
"""Offline speech recognition (Vosk) from a local microphone or from ROS audio topics.

  pub  speech/partial  std_msgs/String  running hypothesis
  pub  speech/final    std_msgs/String  utterance after end-of-speech

source:=mic    (default) this computer's microphone via sounddevice
source:=topic  audio_common_msgs:
                 /microphone/audio          AudioData         (default)
                 /microphone/audio_stamped  AudioDataStamped  (use_stamped:=true)
                 /microphone/audio_info     AudioInfo         sample rate / channels

  python3 stt.py
  python3 stt.py --ros-args -p device:=3              # see: python3 -m sounddevice
  python3 stt.py --ros-args -p source:=topic
  python3 stt.py --ros-args -p source:=topic -p use_stamped:=true

Self-cancellation: while anything is published on mute_topic (default /audio,
e.g. the robot's own TTS output), incoming audio is discarded so the robot does
not recognize its own voice. Listening resumes mute_hold seconds after the last
message. Any message type works; it is detected from the ROS graph.

  python3 stt.py --ros-args -p mute_topic:=/audio -p mute_hold:=0.5
  python3 stt.py --ros-args -p mute_topic:=/tts/speech  -p source:=topic -p mute_hold:=0.5
  python3 stt.py --ros-args -p mute_topic:=''         # disable
"""

import json
import os
import queue
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from vosk import KaldiRecognizer, Model, SetLogLevel

DEFAULT_MODEL = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "vosk-model-ja-0.22"
)
SAMPLE_RATE = 16000
BLOCK_SIZE = 1600  # 100 ms (mic mode)


def join_words(text):
    """Vosk separates Japanese words by spaces; drop them."""
    return "".join(text.split())


class SttNode(Node):
    def __init__(self):
        super().__init__("stt")
        self.declare_parameter("source", "mic")  # 'mic' or 'topic'
        self.declare_parameter("model_path", DEFAULT_MODEL)
        self.declare_parameter("device", "")  # mic: '' = default, or index / name
        self.declare_parameter("use_stamped", False)  # topic: use audio_stamped
        self.declare_parameter("mute_topic", "/audio")  # '' = never mute
        self.declare_parameter("mute_hold", 0.5)  # s to stay muted after last msg
        source = self.get_parameter("source").value
        model_path = self.get_parameter("model_path").value

        SetLogLevel(-1)
        self.get_logger().info(f"loading Vosk model {model_path} ...")
        self.model = Model(model_path)
        self.rate = SAMPLE_RATE
        self.channels = 1
        self.rec = None
        self.last_partial = ""
        self.audio = queue.Queue()
        self.stream = None
        self.mute_hold = float(self.get_parameter("mute_hold").value)
        self.mute_until = 0.0  # time.monotonic() deadline
        self.muted = False

        self.pub_partial = self.create_publisher(String, "speech/partial", 10)
        self.pub_final = self.create_publisher(String, "speech/final", 10)

        if source == "mic":
            self._start_mic()
        elif source == "topic":
            self._start_topic()
        else:
            raise ValueError(f"source must be 'mic' or 'topic', got {source!r}")
        self._start_mute()
        self.create_timer(0.02, self.process)

    # ---------------------------------------------------------------- sources
    def _start_mic(self):
        import sounddevice as sd

        device = self.get_parameter("device").value
        device = int(device) if device.isdigit() else (device or None)
        self.stream = sd.RawInputStream(
            samplerate=SAMPLE_RATE,
            blocksize=BLOCK_SIZE,
            device=device,
            dtype="int16",
            channels=1,
            callback=lambda indata, frames, t, status: self.audio.put(bytes(indata)),
        )
        self.stream.start()
        self.get_logger().info(f"mic: {sd.query_devices(device, 'input')['name']}")

    def _start_topic(self):
        from audio_common_msgs.msg import AudioData, AudioDataStamped, AudioInfo

        self.create_subscription(AudioInfo, "/microphone/audio_info", self.on_info, 10)
        if self.get_parameter("use_stamped").value:
            self.create_subscription(
                AudioDataStamped,
                "/microphone/audio_stamped",
                lambda m: self.on_audio(m.audio),
                100,
            )
        else:
            self.create_subscription(AudioData, "/microphone/audio", self.on_audio, 100)
        self.get_logger().info("waiting for /microphone/* topics (16-bit PCM expected)")

    def on_info(self, msg):
        if (msg.sample_rate, msg.channels) != (self.rate, self.channels):
            self.rate, self.channels = int(msg.sample_rate), max(int(msg.channels), 1)
            self.rec = None  # recreate with the new rate
            self.get_logger().info(f"audio: {self.rate} Hz, {self.channels} ch")

    def on_audio(self, msg):
        pcm = bytes(msg.data)
        if self.channels > 1:  # keep the first channel only
            n = len(pcm) // (2 * self.channels) * 2 * self.channels
            pcm = np.frombuffer(pcm[:n], np.int16)[:: self.channels].tobytes()
        self.audio.put(pcm)

    # ------------------------------------------------------ self-cancellation
    def _start_mute(self):
        topic = self.get_parameter("mute_topic").value
        if not topic:
            return
        self.mute_topic = self.resolve_topic_name(topic)
        self.get_logger().info(f"muted while {self.mute_topic} is published")
        # the message type is unknown until a publisher appears: poll the graph
        self.mute_timer = self.create_timer(1.0, self._try_subscribe_mute)
        self._try_subscribe_mute()

    def _try_subscribe_mute(self):
        pubs = self.get_publishers_info_by_topic(self.mute_topic)
        if not pubs:
            return
        msg_type = pubs[0].topic_type
        self.create_subscription(
            get_message(msg_type),
            self.mute_topic,
            self._on_mute_msg,
            qos_profile_sensor_data,  # best effort: matches any publisher
            raw=True,  # no need to deserialize
        )
        self.mute_timer.cancel()
        self.get_logger().info(f"subscribed {self.mute_topic} [{msg_type}]")

    def _on_mute_msg(self, _):
        self.mute_until = time.monotonic() + self.mute_hold

    def _update_mute(self):
        muted = time.monotonic() < self.mute_until
        if muted != self.muted:
            self.muted = muted
            self.get_logger().info("muted" if muted else "listening")
            if muted:  # forget the half-heard utterance (likely our own voice)
                if self.rec is not None:
                    self.rec.Reset()
                if self.last_partial:
                    self.last_partial = ""
                    self.pub_partial.publish(String(data=""))
        return muted

    # ------------------------------------------------------------ recognition
    def process(self):
        while True:
            if self._update_mute():
                while not self.audio.empty():  # drop audio captured while muted
                    self.audio.get_nowait()
                return
            try:
                pcm = self.audio.get_nowait()
            except queue.Empty:
                return
            if self.rec is None:
                self.rec = KaldiRecognizer(self.model, self.rate)
            if self.rec.AcceptWaveform(pcm):
                text = join_words(json.loads(self.rec.Result()).get("text", ""))
                self.last_partial = ""
                if text:
                    self.get_logger().info(f"heard: {text}")
                    self.pub_final.publish(String(data=text))
            else:
                partial = join_words(
                    json.loads(self.rec.PartialResult()).get("partial", "")
                )
                if partial != self.last_partial:
                    self.last_partial = partial
                    self.pub_partial.publish(String(data=partial))

    def shutdown(self):
        if self.stream:
            self.stream.stop()
            self.stream.close()


def main():
    rclpy.init()
    node = SttNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
