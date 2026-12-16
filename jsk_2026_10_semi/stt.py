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
"""

import json
import os
import queue

import numpy as np
import rclpy
from rclpy.node import Node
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

        self.pub_partial = self.create_publisher(String, "speech/partial", 10)
        self.pub_final = self.create_publisher(String, "speech/final", 10)

        if source == "mic":
            self._start_mic()
        elif source == "topic":
            self._start_topic()
        else:
            raise ValueError(f"source must be 'mic' or 'topic', got {source!r}")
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

    # ------------------------------------------------------------ recognition
    def process(self):
        while True:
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
