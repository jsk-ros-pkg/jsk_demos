#!/usr/bin/env python3
import json
import time
from pathlib import Path

import rospy
from std_msgs.msg import Float32, String


class AtekkoQRInput:
    HINTS = {"700": "s", "800": "y", "801": "n", "802": "u"}
    QR_DISTANCE_THRESHOLD = 0.10
    RESCAN_INTERVAL = 1.0  # The QR reader publishes visible cards every 0.5 seconds.

    def __init__(self):
        rospy.init_node("atekko_qr_input")

        card_path = Path(__file__).resolve().with_name("atekko_theme_card.json")
        with card_path.open(encoding="utf-8") as card_file:
            self.themes = {str(card["id"]): card["text"] for card in json.load(card_file)}

        self.cur_state = "unknown"
        self.last_qr_distance = float("nan")
        self.last_seen = {}
        self.accepted = False

        self.pub_theme = rospy.Publisher("/atekko_theme", String, queue_size=1)
        self.pub_hint = rospy.Publisher("/atekko_hint", String, queue_size=1)

        rospy.Subscriber("/kashiwagi_state", String, self.state_callback, queue_size=1)
        rospy.Subscriber("/qr_distance", Float32, self.depth_update_callback, queue_size=1)
        rospy.Subscriber("/qr_data", String, self.qr_callback, queue_size=1)

        rospy.loginfo("Atekko QR Input started")

    def state_callback(self, msg):
        if msg.data != self.cur_state:
            self.accepted = False
            self.cur_state = msg.data

    def depth_update_callback(self, msg):
        self.last_qr_distance = msg.data

    def qr_callback(self, msg):
        card_id = msg.data.strip()
        if card_id in self.last_seen:
            now = time.monotonic()
            previously_seen = self.last_seen[card_id]
            self.last_seen[card_id] = now
            if now - previously_seen < self.RESCAN_INTERVAL:
                return
            del self.last_seen[card_id]

        if self.accepted:
            return

        if self.cur_state == "atekko:theme_waiting" and card_id in self.themes:
            publisher, value = self.pub_theme, self.themes[card_id]
        elif self.cur_state == "atekko:hint_waiting" and card_id in self.HINTS:
            publisher, value = self.pub_hint, self.HINTS[card_id]
        else:
            return

        if self.last_qr_distance > self.QR_DISTANCE_THRESHOLD:
            rospy.logwarn_throttle(1.0, "QR code is far from robot")
            return

        self.accepted = True
        self.last_seen[card_id] = time.monotonic()
        publisher.publish(value)
        rospy.loginfo("Atekko QR %s: %s", card_id, value)


if __name__ == "__main__":
    try:
        AtekkoQRInput()
        rospy.spin()
    except (rospy.ROSInterruptException, KeyboardInterrupt):
        pass
