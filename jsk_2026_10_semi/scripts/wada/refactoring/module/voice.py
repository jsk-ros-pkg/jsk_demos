#!/usr/bin/env python3
import subprocess

from std_msgs.msg import String


class Speak:
    def __init__(self, node):
        self.node = node

        self.publisher = node.create_publisher(String,"/robotsound_jp/text",10)

        self.process = subprocess.Popen([
            "ros2", "launch",
            "voicevox",
            "voicevox_texttospeech.launch.xml",
            "output_type:=audio",
            "volume_scale:=2.0"
        ])

    def speak(self, text: str):
        msg = String()
        msg.data = text
        #self.publisher.publish(msg)

    def shutdown(self):
        self.process.terminate()

        