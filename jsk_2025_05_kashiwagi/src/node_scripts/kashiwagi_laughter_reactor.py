#!/usr/bin/env python3
"""笑い声が聞こえたら, 柏木さんも笑い返す.

yamnet_ros の /yamnet_ros/sound_detection (target_labels を笑い声にしたもの) を受け取り,
聞いている状態のときだけ <mode>:laugh に移って, data/kashiwagi_laughter_*.wav を1つ再生する.
再生が終わったら元の状態に戻す (戻せなかったときは kashiwagi_time_manager が戻す).

話している途中や動いている途中に割り込まないよう, 下の LAUGH_STATES に挙げた状態でだけ笑う.
"""
import glob
import os
import random

import actionlib
import rospkg
import rospy
from sound_play.msg import SoundRequest, SoundRequestAction, SoundRequestGoal
from std_msgs.msg import String
from yamnet_ros.msg import SoundDetection

from jsk_2025_05_kashiwagi.srv import SetKashiwagiState

# 笑い返してよい状態 → (笑っている間の状態, 笑い終わったら戻る状態)
LAUGH_STATES = {
    "daily:normal": ("daily:laugh", "daily:normal"),
    # 喜んでいるときに笑われたら笑い返す. happy は time_manager で daily:normal に戻るので, 笑い終わりも daily:normal へ
    "daily:happy": ("daily:laugh", "daily:normal"),
    "talking_game:listening_turn": ("talking_game:laugh", "talking_game:listening_turn"),
    "katakanashi:playing": ("katakanashi:laugh", "katakanashi:playing"),
    "shiritori:listening_turn": ("shiritori:laugh", "shiritori:listening_turn"),
    "free_talk:listening_turn": ("free_talk:laugh", "free_talk:listening_turn"),
    "singing:listening_turn": ("singing:laugh", "singing:listening_turn"),
    "atekko:theme_waiting": ("atekko:laugh", "atekko:theme_waiting"),
    "atekko:hint_waiting": ("atekko:laugh", "atekko:hint_waiting"),
    "atekko:ready_to_speak": ("atekko:laugh", "atekko:ready_to_speak"),
    "propose_game:playing": ("propose_game:laugh", "propose_game:playing"),
    "propose_game:ready_to_speak": ("propose_game:laugh", "propose_game:ready_to_speak"),
    "move:staying": ("move:laugh", "move:staying"),
}


class LaughterReactor:
    def __init__(self):
        rospy.init_node("kashiwagi_laughter_reactor")
        rospy.sleep(1.0)

        data_dir = os.path.join(rospkg.RosPack().get_path("jsk_2025_05_kashiwagi"), "data")
        self.sound_files = sorted(glob.glob(os.path.join(data_dir, "kashiwagi_laughter_*.wav")))
        if not self.sound_files:
            rospy.logerr(f"No kashiwagi_laughter_*.wav in {data_dir}")
        self.cooldown = rospy.Duration(rospy.get_param("~cooldown", 5.0))  # 笑い終わってから次に笑えるまで

        self.cur_state = "unknown"
        self.laughing = None  # (笑っている間の状態, 戻る状態)
        self.last_file = None
        self.last_laugh_end = rospy.Time(0)

        self.set_state_srv = rospy.ServiceProxy("/set_kashiwagi_state", SetKashiwagiState)
        self.client = actionlib.SimpleActionClient("/robotsound_jp", SoundRequestAction)
        self.client.wait_for_server()
        rospy.Subscriber("/kashiwagi_state", String, self.state_callback, queue_size=1)
        rospy.Subscriber("/yamnet_ros/sound_detection", SoundDetection, self.detection_callback, queue_size=1)
        rospy.loginfo(f"Launching laughter reactor node ({len(self.sound_files)} laughter files) ....")
        rospy.spin()

    def state_callback(self, msg):
        self.cur_state = msg.data

    def set_state(self, new_state):
        try:
            resp = self.set_state_srv(new_state)
            return resp.success
        except rospy.ServiceException as e:
            rospy.logerr(f"Service call failed: {e}")
            return False

    def detection_callback(self, msg):
        if self.laughing or not self.sound_files or self.cur_state not in LAUGH_STATES:
            return
        if rospy.Time.now() - self.last_laugh_end < self.cooldown:
            return
        laugh_state, return_state = LAUGH_STATES[self.cur_state]
        rospy.loginfo(f'Heard "{msg.label}" ({msg.score:.2f}) in {self.cur_state} → {laugh_state}')
        if not self.set_state(laugh_state):
            return
        self.laughing = (laugh_state, return_state)

        # 同じ笑い声が続かないようにする
        candidates = [f for f in self.sound_files if f != self.last_file] or self.sound_files
        self.last_file = random.choice(candidates)
        goal = SoundRequestGoal()
        goal.sound_request.sound = SoundRequest.PLAY_FILE
        goal.sound_request.command = SoundRequest.PLAY_ONCE
        goal.sound_request.arg = self.last_file
        goal.sound_request.volume = 1.0
        rospy.loginfo(f"Playing: {self.last_file}")
        self.client.send_goal(goal, done_cb=self.done_callback)

    def done_callback(self, state, result):
        laugh_state, return_state = self.laughing
        # 笑っている間にほかのノードが状態を変えていたら, そちらを優先する
        if self.cur_state == laugh_state:
            self.set_state(return_state)
        self.last_laugh_end = rospy.Time.now()
        self.laughing = None


if __name__ == "__main__":
    try:
        LaughterReactor()
    except rospy.ROSInterruptException:
        pass
