#!/usr/bin/env python3
import rospy
from std_msgs.msg import String, Float32
import kashiwagi_utils

class MotionManager:
    def __init__(self):
        self.current_kashiwagi_state = "unknown"
        self.prev_kashiwagi_state = "unknown"
        rospy.Subscriber('/kashiwagi_state', String, self.state_callback, queue_size=1)
        rospy.Subscriber('/neck_yaw_angle', Float32, self.look_at_direction_callback, queue_size=1)

        self.neck_yaw_angle = 0
        kashiwagi_utils.servo_on()
        rospy.loginfo("Launching Motion Manager node ....")

        self.rate = rospy.Rate(5)  # 5Hz で動作チェック
        self.main_loop()

    def state_callback(self, msg):
        self.current_kashiwagi_state = msg.data

    def look_at_direction_callback(self, msg):
        self.neck_yaw_angle = msg.data
        
    def main_loop(self):
        while not rospy.is_shutdown():
            print(self.neck_yaw_angle)
            if self.current_kashiwagi_state == "talking_game:speaking_turn":
                kashiwagi_utils.speaking_mode()  # 繰り返し実行される
            elif self.current_kashiwagi_state == "katakanashi:speaking_turn":
                kashiwagi_utils.speaking_mode()  # 繰り返し実行される
            elif self.current_kashiwagi_state == "shiritori:speaking_turn":
                kashiwagi_utils.speaking_mode()  # 繰り返し実行される
            elif self.current_kashiwagi_state == "free_talk:speaking_turn":
                kashiwagi_utils.speaking_mode()  # 繰り返し実行される
            elif self.current_kashiwagi_state == "propose_game:speaking_turn":
                kashiwagi_utils.patapata_mode()  # 繰り返し実行される
            elif self.current_kashiwagi_state == "looking:speaking_turn":
                kashiwagi_utils.patapata_mode()  # 繰り返し実行される
            elif self.current_kashiwagi_state == "atekko:speaking_turn":
                kashiwagi_utils.patapata_mode()  # 繰り返し実行される
            elif self.current_kashiwagi_state == "daily:introduction":
                kashiwagi_utils.speaking_mode()
            elif self.current_kashiwagi_state == "daily:singing":
                kashiwagi_utils.speaking_mode()
            elif self.current_kashiwagi_state in ["singing:singing", "singing:speaking_turn"]:
                kashiwagi_utils.speaking_mode()
            elif self.current_kashiwagi_state == "talking_game:listening_turn":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "katakanashi:playing":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "shiritori:listening_turn":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "free_talk:listening_turn":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "singing:listening_turn":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "propose_game:playing":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state in ["atekko:ready_to_speak", "atekko:theme_waiting", "atekko:hint_waiting"]:
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "talking_game:thinking_turn":
                kashiwagi_utils.thinking_mode()
            elif self.current_kashiwagi_state == "katakanashi:thinking_turn":
                kashiwagi_utils.thinking_mode()
            elif self.current_kashiwagi_state == "free_talk:thinking_turn":
                kashiwagi_utils.thinking_mode()
            elif self.current_kashiwagi_state == "singing:thinking_turn":
                kashiwagi_utils.thinking_mode()
            elif self.current_kashiwagi_state == "shiritori:thinking_turn":
                kashiwagi_utils.thinking_mode()
            elif self.current_kashiwagi_state == "looking:thinking":
                kashiwagi_utils.thinking_mode()
            elif self.current_kashiwagi_state == "propose_game:thinking_turn" or self.current_kashiwagi_state == "propose_game:preparing_speech":
                kashiwagi_utils.thinking_mode()
            elif self.current_kashiwagi_state == "atekko:thinking_turn" or self.current_kashiwagi_state == "atekko:preparing_speech":
                kashiwagi_utils.thinking_mode()
            elif self.current_kashiwagi_state == "propose_game:ready_to_speak":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "daily:normal":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "daily:waking_up":
                kashiwagi_utils.init_pose()
            elif self.current_kashiwagi_state == "daily:happy":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "daily:goodbye":
                kashiwagi_utils.goodbye()
            elif self.current_kashiwagi_state == "idle":
                kashiwagi_utils.breath_mode()
            elif self.current_kashiwagi_state == "move:staying":
                kashiwagi_utils.breath_mode_and_look_at_direction(self.neck_yaw_angle)
            elif self.current_kashiwagi_state == "move:surprised":
                kashiwagi_utils.init_pose()
            elif self.current_kashiwagi_state == "move:approaching_person":
                kashiwagi_utils.moving_mode()
            elif self.current_kashiwagi_state == "move:finding_person":
                kashiwagi_utils.look_around_mode()
            elif self.current_kashiwagi_state == "move:found_person":
                kashiwagi_utils.init_pose()
            elif self.current_kashiwagi_state == "move:goal":
                kashiwagi_utils.patapata_mode()  # 繰り返し実行される
            elif self.current_kashiwagi_state in ["daily:laugh", "talking_game:laugh", "katakanashi:laugh", "shiritori:laugh", "free_talk:laugh", "singing:laugh", "atekko:laugh", "propose_game:laugh", "move:laugh"]:
                kashiwagi_utils.patapata_mode()  # 笑っている間, 繰り返し実行される
            self.rate.sleep()

if __name__ == '__main__':
    try:
        MotionManager()
    except rospy.ROSInterruptException:
        pass
