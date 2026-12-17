#!/usr/bin/env python3
import rospy
from std_msgs.msg import String
from jsk_2025_05_kashiwagi.srv import SetKashiwagiState

# 笑い終わったら戻る状態. ふつうは kashiwagi_laughter_reactor が再生後に戻すので, ここは保険.
LAUGH_RETURN_STATES = {
    "daily:laugh": "daily:normal",
    "talking_game:laugh": "talking_game:listening_turn",
    "katakanashi:laugh": "katakanashi:playing",
    "shiritori:laugh": "shiritori:listening_turn",
    "free_talk:laugh": "free_talk:listening_turn",
    "singing:laugh": "singing:listening_turn",
}
# 待ち状態が複数あるモードは, 笑う前の状態に戻す
LAUGH_TO_PREV_STATES = ["atekko:laugh", "propose_game:laugh", "move:laugh"]
LAUGH_STATES = list(LAUGH_RETURN_STATES) + LAUGH_TO_PREV_STATES


class StateAutoResetter:
    def __init__(self):
        rospy.init_node("kashiwagi_state_resetter")
        rospy.sleep(1)

        self.target_states = ["daily:happy", "daily:waking_up", "daily:goodbye", "daily:time_signal", "talking_game:starting", "talking_game:happy", "move:surprised", "katakanashi:starting", "katakanashi:happy", "move:happy", "move:goal", "shiritori:starting", "shiritori:happy", "free_talk:starting", "free_talk:happy", "propose_game:happy", "propose_game:starting", "atekko:happy", "atekko:starting", "singing:starting", "singing:happy"] + LAUGH_STATES
        self.timeout_duration = rospy.Duration(5.0)  # 5秒

        self.cur_state = "unknown"
        self.prev_state = "unknown"
        self.state_enter_time = rospy.Time.now()

        rospy.Subscriber("/kashiwagi_state", String, self.state_callback, queue_size=1)
        self.set_state_srv = rospy.ServiceProxy('/set_kashiwagi_state', SetKashiwagiState)

        self.timer = rospy.Timer(rospy.Duration(1.0), self.check_state_timeout)

        rospy.loginfo("Launching State AutoResetter node ....")
        rospy.spin()

    def state_callback(self, msg):
        new_state = msg.data
        if new_state != self.cur_state:
            rospy.loginfo(f"State changed: {self.cur_state} → {new_state}")
            self.prev_state = self.cur_state
            self.cur_state = new_state
            self.state_enter_time = rospy.Time.now()

    def check_state_timeout(self, event):
        if self.cur_state in self.target_states:
            if self.cur_state in ["daily:happy", "daily:waking_up", "daily:goodbye"]:
                req_state = "daily:normal"
            elif self.cur_state in ["talking_game:starting", "talking_game:happy"]:
                req_state = "talking_game:listening_turn"
            elif self.cur_state in ["move:surprised"]:
                req_state = "move:staying"
            elif self.cur_state in ["katakanashi:starting", "katakanashi:happy"]:
                req_state = "katakanashi:playing"
            elif self.cur_state in ["shiritori:starting", "shiritori:happy"]:
                req_state = "shiritori:listening_turn"
            elif self.cur_state in ["propose_game:starting", "propose_game:happy"]:
                req_state = "propose_game:playing"
            elif self.cur_state in ["free_talk:starting", "free_talk:happy"]:
                req_state = "free_talk:listening_turn"
            elif self.cur_state in ["singing:starting", "singing:happy"]:
                req_state = "singing:listening_turn"
            elif self.cur_state in ["move:happy", "move:goal"]:
                req_state = "move:staying"
            elif self.cur_state in ["daily:time_signal"]:
                req_state = "daily:normal"
            elif self.cur_state in ["atekko:starting"]:
                req_state = "atekko:theme_waiting"
            elif self.cur_state in ["atekko:happy"] + LAUGH_TO_PREV_STATES:
                req_state = self.prev_state
            elif self.cur_state in LAUGH_RETURN_STATES:
                req_state = LAUGH_RETURN_STATES[self.cur_state]

            elapsed = rospy.Time.now() - self.state_enter_time
            if elapsed >= self.timeout_duration:
                rospy.loginfo(f"State '{self.cur_state}' timed out after {elapsed.to_sec()}s. Resetting to '{req_state}'.")
                try:
                    resp = self.set_state_srv(req_state)
                    if resp.success:
                        rospy.loginfo(f"State reset successful: {resp.message}")
                    else:
                        rospy.logwarn(f"State reset failed: {resp.message}")
                except rospy.ServiceException as e:
                    rospy.logerr(f"Failed to call service: {e}")

if __name__ == "__main__":
    try:
        StateAutoResetter()
    except rospy.ROSInterruptException:
        pass
