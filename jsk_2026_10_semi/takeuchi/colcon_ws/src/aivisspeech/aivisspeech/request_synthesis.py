"""AivisSpeech counterpart of voicevox's request_synthesis.py.

--output-type audio (ROS node `aivisspeech_audio`):
  sub  text        std_msgs/String                 speak it
  sub  robotsound  sound_play_msgs/SoundRequest    SAY + PLAY_ONCE (arg2: speaker)
  act  robotsound  sound_play_msgs/action/SoundRequest  (waits for the speech to end)
  pub  audio       audio_common_msgs/AudioData     mono S16LE PCM, 0.1 s chunks at playback speed
  pub  audio_info  audio_common_msgs/AudioInfo     (transient local)
  params: speaker (id or name, '' = AIVISSPEECH_DEFAULT_SPEAKER_ID), sample_rate, volume_scale

text2wave (wav mode, run by sound_play):  text2wave -eval '(SPEAKER)' TEXTFILE -o OUT.wav
"""

import argparse
import sys
import threading
import time

from aivisspeech import client


def text2wave_main(argv=None):
    parser = argparse.ArgumentParser(description='text2wave for sound_play with AivisSpeech')
    parser.add_argument('-eval', '--evaluate', default='')
    parser.add_argument('-o', '--output', required=True)
    parser.add_argument('text')
    args = parser.parse_args(argv)
    with open(args.text, 'rb') as f:
        speech_text = f.readline().decode('utf-8').strip()
    speaker_id = client.get_speaker_id(args.evaluate)
    wav = client.synthesize_wav(speech_text, speaker_id)
    with open(args.output, 'wb') as f:
        f.write(wav)


def run_audio_node():
    import rclpy
    from audio_common_msgs.msg import AudioData, AudioInfo
    from builtin_interfaces.msg import Duration
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sound_play_msgs.action import SoundRequest as SoundRequestAction
    from sound_play_msgs.msg import SoundRequest
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('aivisspeech_audio')
    log = node.get_logger()
    node.declare_parameter('speaker', '', ParameterDescriptor(dynamic_typing=True))
    sample_rate = int(node.declare_parameter('sample_rate', 16000).value)
    volume_scale = float(node.declare_parameter('volume_scale', 1.0).value)

    pub_audio = node.create_publisher(AudioData, 'audio', 10)
    pub_audio_info = node.create_publisher(
        AudioInfo, 'audio_info',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pub_audio_info.publish(AudioInfo(
        channels=1, sample_rate=sample_rate, sample_format='S16LE',
        bitrate=sample_rate * 16, coding_format='wave'))

    speech_lock = threading.Lock()

    def speak(text, speaker='', canceled=lambda: False, feedback=None, volume=1.0):
        # serialize topic and action requests so their PCM chunks never interleave
        if not speech_lock.acquire(False):
            raise RuntimeError('Another speech request is already being processed')
        try:
            if canceled() or not rclpy.ok():
                return False
            speaker_id = client.get_speaker_id(
                speaker or node.get_parameter('speaker').value)
            wav = client.synthesize_wav(text, speaker_id, sample_rate)
            pcm = client.wav_to_pcm(wav, sample_rate, volume_scale * volume)
            chunk_bytes = max(1, sample_rate // 10) * 2
            start = time.monotonic()
            for offset in range(0, len(pcm), chunk_bytes):
                if canceled() or not rclpy.ok():
                    return False
                chunk = pcm[offset:offset + chunk_bytes]
                pub_audio.publish(AudioData(data=chunk))
                elapsed = (offset + len(chunk)) / (sample_rate * 2.0)
                if feedback is not None:
                    feedback(elapsed)
                time.sleep(max(0.0, start + elapsed - time.monotonic()))
            if canceled() or not rclpy.ok():
                return False
            log.info('Published {:.2f} sec of speech'.format(len(pcm) / (sample_rate * 2.0)))
            return True
        finally:
            speech_lock.release()

    def topic_speak(text, speaker=''):
        try:
            speak(text, speaker)
        except Exception as e:
            log.error('Failed to synthesize {}: {}'.format(text, e))

    def supported(goal):
        req = goal.sound_request
        return req.sound == SoundRequest.SAY and req.command == SoundRequest.PLAY_ONCE

    action_lock = threading.Lock()  # accept one goal at a time

    def accept_goal(goal):
        if supported(goal) and action_lock.acquire(False):
            return GoalResponse.ACCEPT
        return GoalResponse.REJECT

    def execute(handle):
        try:
            result = SoundRequestAction.Result()

            def feedback(elapsed):
                msg = SoundRequestAction.Feedback()
                msg.playing = True
                ns = int(elapsed * 1e9)
                msg.stamp = Duration(sec=ns // 1000000000, nanosec=ns % 1000000000)
                result.stamp = msg.stamp
                handle.publish_feedback(msg)

            req = handle.request.sound_request
            try:
                done = speak(req.arg, req.arg2, lambda: handle.is_cancel_requested,
                             feedback, req.volume)
            except Exception as e:
                log.error('Speech action failed: {}'.format(e))
                done = False
            result.playing = False
            if handle.is_cancel_requested:
                handle.canceled()
            elif done:
                handle.succeed()
            else:
                handle.abort()
            return result
        finally:
            action_lock.release()

    ActionServer(
        node, SoundRequestAction, 'robotsound', execute,
        goal_callback=accept_goal,
        cancel_callback=lambda handle: CancelResponse.ACCEPT,
        callback_group=ReentrantCallbackGroup())

    def sound_request_callback(msg):
        # arg2 is the voice of SoundClient.say(text, voice=...)
        if msg.sound == SoundRequest.SAY and msg.command == SoundRequest.PLAY_ONCE:
            topic_speak(msg.arg, msg.arg2)

    topic_group = MutuallyExclusiveCallbackGroup()
    node.create_subscription(String, 'text', lambda msg: topic_speak(msg.data), 10,
                             callback_group=topic_group)
    node.create_subscription(SoundRequest, 'robotsound', sound_request_callback, 10,
                             callback_group=topic_group)
    log.info('AivisSpeech engine at {}:{}, {} Hz'.format(client.HOST, client.PORT, sample_rate))

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    # --output-type is parsed first, as ROS arguments (remappings) follow it
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--output-type', choices=['wav', 'audio'], default='wav')
    args, rest = parser.parse_known_args()
    if args.output_type == 'audio':
        run_audio_node()
    else:
        text2wave_main(rest)


if __name__ == '__main__':
    sys.exit(main())
