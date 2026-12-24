#!/usr/bin/env python3
from .config import HandRobotConfig
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from typing import Dict, Iterable
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from action_msgs.msg import GoalStatus
import time

class HandController:
    def __init__(self, show_log, node):
        self.show_log = show_log
        self.show_log("手の操作関連の初期化を行います")
        self.action_clients: Dict[str, ActionClient] = {}
        self.action_names: Dict[str, str] = {}
        self.is_moving = {"right": False, "left": False}
        self.last_success = {"right": None, "left": None}
        self.action_names["right"] =HandRobotConfig.right_action_topic
        self.action_names["left"] = HandRobotConfig.left_action_topic
        self.action_clients["right"] = ActionClient(node, FollowJointTrajectory, self.action_names["right"])
        self.action_clients["left"] = ActionClient(node, FollowJointTrajectory, self.action_names["left"])
        self.goal_handles = {"right": None,"left": None}
        self.cancel_requested = {"right": False,"left": False}
        self.cancel_sent = {"right": False,"left": False}
        self.goal_start_time = {"right": None,"left": None}
        self.wait_for_action_servers()
        self.show_log("手の操作関連の初期化を終了しました")

    #手を管理するサーバーの応答待ち
    def wait_for_action_servers(self) -> None:
            for side, client in self.action_clients.items():
                if not client.wait_for_server(timeout_sec=HandRobotConfig.server_timeout_sec):
                    raise RuntimeError(f"{side} hand action server is not available: {self.action_names[side]}")

    #目標時間の決定
    def make_point(self, positions: Iterable[float], time_from_start_sec: float) -> JointTrajectoryPoint:
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start.sec = int(time_from_start_sec)
        point.time_from_start.nanosec = int(
            round((time_from_start_sec - point.time_from_start.sec) * 1e9)
        )
        if point.time_from_start.nanosec >= 1000000000:
            point.time_from_start.sec += 1
            point.time_from_start.nanosec -= 1000000000
        return point

    #目標位置の決定
    def make_goal(self, joint_names: Iterable[str], points: Iterable[JointTrajectoryPoint]) -> FollowJointTrajectory.Goal:
        trajectory = JointTrajectory()
        trajectory.joint_names = list(joint_names)
        trajectory.points = list(points)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        return goal
    
    #開くときのゴール
    def make_open_goal(self, joint_names: Iterable[str]) -> FollowJointTrajectory.Goal:
        ordered_joint_names = list(joint_names)
        point = self.make_point(HandRobotConfig.hand_OPEN_POSITIONS, HandRobotConfig.move_time)
        return self.make_goal(ordered_joint_names, [point])

    #閉じるときのゴール
    def make_close_goal(self, joint_names: Iterable[str]) -> FollowJointTrajectory.Goal:
        ordered_joint_names = list(joint_names)
        point = self.make_point(HandRobotConfig.hand_CLOSED_POSITIONS, HandRobotConfig.move_time)
        return self.make_goal(ordered_joint_names, [point])

    #ゴールにいけるか
    def goal_response_callback(self, side: str, label: str, future) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.is_moving[side] = False
            self.last_success[side] = False
            self.show_log("%s %s の目標は拒否されました" % (side, label),"error")
            return
        self.goal_handles[side] = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda done_future, side=side, label=label: self.result_callback(side, label, done_future))
        if self.cancel_requested[side]:
            self.cancel_goal(side)

    #結果のコールバック
    def result_callback(self, side: str, label: str, future) -> None:
        try:
            response = future.result()
            result = response.result
            success = (response.status == GoalStatus.STATUS_SUCCEEDED and result.error_code == FollowJointTrajectory.Result.SUCCESSFUL)
            self.last_success[side] = success
            if not success:
                self.show_log(f"{side} {label} failed: {result.error_string}","error")
        except Exception as e:
            self.last_success[side] = False
            self.show_log(f"Hand result error: {e}", "error")
        finally:
            self.is_moving[side] = False
            self.goal_handles[side] = None
            self.goal_start_time[side] = None



    def timer_callback(self,hand_name: str, hand_state: str):
        goal_msg = None
        cilent = None
        if hand_name =="right":
            client = self.action_clients["right"]
            if hand_state == "open":
                goal_msg = self.make_open_goal(HandRobotConfig.hand_RIGHT_JOINTS)
            elif hand_state =="close":
                goal_msg = self.make_close_goal(HandRobotConfig.hand_RIGHT_JOINTS)
            else:
                self.show_log("右手をどうしたいのかはっきりしてください","error")
                return
        elif hand_name =="left":
            client = self.action_clients["left"]
            if hand_state == "open":
                goal_msg = self.make_open_goal(HandRobotConfig.hand_LEFT_JOINTS)
            elif hand_state =="close":
                goal_msg = self.make_close_goal(HandRobotConfig.hand_LEFT_JOINTS)
            else:
                self.show_log("左手をどうしたいのかはっきりしてください","error")
                return
        else:
            self.show_log("右手なのか左手なのかはっきりしてください","error")
            return
        if self.is_moving[hand_name]:
            return False
        self.is_moving[hand_name] = True
        self.last_success[hand_name] = None
        self.goal_handles[hand_name] = None
        self.cancel_requested[hand_name] = False
        self.cancel_sent[hand_name] = False
        self.goal_start_time[hand_name] = time.monotonic()
        try:
            future = client.send_goal_async(goal_msg)
            future.add_done_callback(lambda done_future, side=hand_name, action=hand_state:self.goal_response_callback(side, action, done_future))
        except Exception as e:
            self.is_moving[hand_name] = False
            self.last_success[hand_name] = False
            self.show_log(f"ハンドのゴールの送信に失敗しました{e}","error")
            return False

        self.show_log("ハンドを動かす指令を送りました")
        return True
    
    def cancel_goal(self, side):
        self.cancel_requested[side] = True
        goal_handle = self.goal_handles[side]
        if goal_handle is None:
            return
        if self.cancel_sent[side]:
            return
        self.cancel_sent[side] = True

        try:
            future = goal_handle.cancel_goal_async()
            future.add_done_callback(lambda f: self.cancel_response_callback(side, f))
        except Exception as e:
            self.show_log(f"{side} cancel failed: {e}", "error")


    def cancel_response_callback(self, side, future):
        try:
            response = future.result()
            if response.goals_canceling:
                self.show_log(f"{side} Hand cancel accepted", "warn")
            else:
                self.show_log(f"{side} Hand cancel rejected", "error")
        except Exception as e:
            self.show_log(f"{side} Hand cancel error: {e}", "error")
