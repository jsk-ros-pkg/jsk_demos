import rclpy
import time

from rclpy.node import Node
from module.voice import Speak


def main():
    rclpy.init()
    node = Node("voice_test")

    speaker = Speak(node)

    time.sleep(15)

    speaker.speak("こんにちは")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        speaker.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()