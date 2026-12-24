#!/usr/bin/env python3
import rclpy
import time

from rclpy.action import ActionClient
from .config import ArmRobotConfig,RealRobotConfig
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from action_msgs.msg import GoalStatus

class ArmController:
    def __init__(self,show_log, node):
        self.show_log = show_log
        self.show_log("腕関連の初期化を行います")
        self.node = node
        if RealRobotConfig.sim == True:
            self.show_log("simモードで起動します")
            self.controller = ArmRobotConfig.controller_topic_sim
        else:
            self.show_log("realモードで起動します")
            self.controller = ArmRobotConfig.controller_topic_real
        self.client = ActionClient(node, FollowJointTrajectory, f"/{self.controller}/follow_joint_trajectory")
        self.show_log("腕の起動に成功しました")
        self.current_joints = {}
        self.is_moving = False
        self.last_success = None
        self.joint_subscription = self.node.create_subscription(JointState, "/joint_states", self.joint_state_callback, 10)
        self.goal_handle = None
        self.cancel_requested = False
        self.goal_start_time = None
        self.goal_response_pending = False
        self.cancel_sent = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)

    def get_hand_pose(self, side):
        if side == "right":
            frame = "R_hand_base_link"
        elif side == "left":
            frame = "L_hand_base_link"
        else:
            return None
        try:
            transform = self.tf_buffer.lookup_transform("pelvis",frame,Time())
            t = transform.transform.translation
            q = transform.transform.rotation
            return {"position": [t.x, t.y, t.z], "orientation": [q.x, q.y, q.z, q.w]}
        except TransformException as e:
            self.show_log(f"TF取得失敗: {e}", "warn")
            return None

    def joint_state_callback(self, msg):
        self.current_joints.update(zip(msg.name, msg.position))

    def make_point(self, current, positions_by_name, sec):
        point = JointTrajectoryPoint()
        point.positions = [positions_by_name.get(name, current[name]) for name in ArmRobotConfig.arm_JOINT_NAMES]
        #point.from_start = Duration(seconds=sec).to_msg()  # secc may be a float
        point.time_from_start = Duration(seconds=sec).to_msg()
        return point

    def upper_body_callback(self, target):
        if not all(name in self.current_joints for name in ArmRobotConfig.arm_JOINT_NAMES):
            self.show_log("関節角度が未取得です", "warn")
            return False
        #重複指令防止
        if self.is_moving:
            self.show_log("腕は現在動作中です","warn")
            return False
        if not self.client.server_is_ready():
            self.show_log("Arm Action Serverが未接続です", "warn")
            return False
        self.show_log("Action Serverへの接続に成功しました")
        
        
        self.show_log("現在の間接角度を取得中")
        current = self.current_joints.copy()
        for name, position in target.items():
            self.show_log("%s: %.2f -> %.2f" % (name, current[name], position))

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ArmRobotConfig.arm_JOINT_NAMES
        goal.trajectory.points = [self.make_point(current,{},0.1),self.make_point(current,target,ArmRobotConfig.arm_move_time)]

        self.is_moving = True
        self.last_success = None
        try:
            self.show_log("間接角度のゴールを送っています")
            self.is_moving = True
            self.last_success = None
            self.goal_handle = None
            self.cancel_requested = False
            self.goal_response_pending = True
            self.goal_start_time = time.monotonic()
            goal_handle = self.client.send_goal_async(goal)
            goal_handle.add_done_callback(self.goal_response_callback)
        except Exception as e:
            self.is_moving = False
            self.goal_response_pending = False
            self.show_log(f"Goalの送信に失敗しました: {e}","error")
            return False

        self.show_log("腕の目標位置を送信しました")
        return True

    def goal_response_callback(self, future):
        self.goal_response_pending = False
        try:
            goal_handle = future.result()

            if not goal_handle.accepted:
                self.show_log("Armゴールが拒否されました","error")
                self.is_moving = False
                self.last_success = False
                self.goal_start_time = None
                return
            self.show_log("ArmGoal受付が完了","info")
            self.goal_handle = goal_handle
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.goal_result_callback)
            if self.cancel_requested:
                self.cancel_goal()
                return
        except Exception as e:
            self.is_moving = False
            self.last_success = False
            self.goal_start_time = None
            self.show_log(f"Goal応答エラー: {e}","error")

    def goal_result_callback(self, future):
        try:
            response = future.result()
            result = response.result

            success =(response.status == GoalStatus.STATUS_SUCCEEDED and result.error_code == FollowJointTrajectory.Result.SUCCESSFUL)
            self.last_success = success

            if success:
                self.show_log("腕が目標位置に到達しました","info")
            else:
                self.show_log(f"腕の動作に失敗: status = {response.status},"
                              f"error_code ={result.error_code},"
                              f"{result.error_string}",
                              "error")
        except Exception as e:
            self.last_success = False
            self.show_log(f"結果取得エラー: {e}","error")
        finally:
            self.is_moving = False
            self.goal_handle = None
            self.goal_start_time = None
            self.goal_response_pending = False

    def cancel_goal(self):
        self.cancel_requested = True
        if self.goal_handle is None:
            return
        if self.cancel_sent:
            return
        self.cancel_sent = True
        try:
            future = self.goal_handle.cancel_goal_async()
            future.add_done_callback(self.cancel_response_callback)
        except Exception as e:
            self.show_log(f"Arm cancel failed: {e}", "error")

    def cancel_response_callback(self, future):
        try:
            response = future.result()
            if len(response.goals_canceling) > 0:
                self.show_log("Arm Goalのキャンセルが受理されました", "warn")
            else:
                self.show_log("Arm Goalのキャンセルが受理されませんでした", "error")
        except Exception as e:
            self.show_log(f"キャンセル要求失敗: {e}", "error")