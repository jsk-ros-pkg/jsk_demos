"""Relay the text (std_msgs/String) it subscribes on text to sound_play
as a SoundRequest to say on robotsound, in the voice ~speaker
(empty: AIVISSPEECH_DEFAULT_SPEAKER_ID of text2wave)"""

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from sound_play_msgs.msg import SoundRequest
from std_msgs.msg import String


def sound_request(text, speaker):
    req = SoundRequest()
    req.sound = SoundRequest.SAY
    req.command = SoundRequest.PLAY_ONCE
    req.volume = 1.0
    req.arg = text
    req.arg2 = str(speaker)
    return req


def main():
    rclpy.init()
    node = rclpy.create_node('text_to_sound_request')
    # speaker is an id (int) or a name (str), read for each message
    node.declare_parameter('speaker', '', ParameterDescriptor(dynamic_typing=True))
    pub = node.create_publisher(SoundRequest, 'robotsound', 10)
    node.create_subscription(String, 'text', lambda msg: pub.publish(
        sound_request(msg.data, node.get_parameter('speaker').value)), 10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
