#!/usr/bin/env python3
"""
Keep the head (waist yaw / pitch) pointed at the center of the detected person.

Subscribes /yolo/cam0/detections_3d (bbox3d is expressed in the pelvis frame:
x forward, y left, z up) and sends short FollowJointTrajectory goals to the
upper body controller so that the waist keeps turning toward the person.

  python3 head_tracker.py
  # for real robot
  python3 head_tracker.py --ros-args -p controller:=gear_sonic_controller
"""

import math

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint
from yolo_msgs.msg import DetectionArray

# upper_body_controller expects all of its joints in every goal
JOINT_NAMES = [
    "waist_yaw_joint",
    "waist_roll_joint",
    "waist_pitch_joint",
    "left_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint",
    "left_elbow_joint",
    "left_wrist_roll_joint",
    "left_wrist_pitch_joint",
    "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint",
    "right_elbow_joint",
    "right_wrist_roll_joint",
    "right_wrist_pitch_joint",
    "right_wrist_yaw_joint",
]

ARM_JOINTS = JOINT_NAMES[3:]

# Poses switched every pose_period seconds: (name, arm joints [rad], waist bow [rad]).
# Unlisted arm joints are 0. Left shoulder_roll > 0 / right < 0 means outward.
# These are rough values: check on mock hardware first and tune.
POSES = [
    # 1. speaker: both arms spread wide open, palms up
    (
        "open_arms",
        {
            "left_shoulder_pitch_joint": -0.3,
            "left_shoulder_roll_joint": 1.3,
            "left_elbow_joint": 0.4,
            "left_wrist_roll_joint": -0.6,
            "right_shoulder_pitch_joint": -0.3,
            "right_shoulder_roll_joint": -1.3,
            "right_elbow_joint": 0.4,
            "right_wrist_roll_joint": 0.6,
        },
        0.0,
    ),
    # 2. butler: bow with the right hand on the chest (elbow bent at a right
    #    angle, forearm across the chest), left hand behind the back.
    #    Elbow 0 = forearm pointing forward, negative = forearm up.
    (
        "butler_bow",
        {
            "left_shoulder_pitch_joint": 0.8,
            "left_shoulder_roll_joint": -0.3,
            "left_elbow_joint": 0.4,
            "right_shoulder_pitch_joint": -0.3,
            "right_shoulder_yaw_joint": 0.8,
            "right_elbow_joint": -0.6,
        },
        0.45,
    ),
    # 3. relaxed standing: arms down at the sides, right elbow slightly bent
    (
        "relaxed",
        {
            "left_shoulder_pitch_joint": 0.1,
            "left_shoulder_roll_joint": 0.15,
            "left_elbow_joint": 0.2,
            "right_shoulder_pitch_joint": 0.1,
            "right_shoulder_roll_joint": -0.15,
            "right_elbow_joint": 0.4,
        },
        0.0,
    ),
]

# Spoken (via /robotsound_jp) each time the pose changes, in a loop
PHRASES = [
    "お茶会へようこそ",
    "あなたの名前をお聞かせ願えませんでしょうか？",
    "では私についてきてください。",
]


class HeadTracker(Node):
    def __init__(self):
        super().__init__("head_tracker")
        controller = self.declare_parameter("controller", "upper_body_controller").value
        self.head_height = self.declare_parameter(
            "head_height", 0.5
        ).value  # head above pelvis [m]
        self.yaw_limit = self.declare_parameter("yaw_limit", 0.8).value  # [rad]
        self.pitch_limit = self.declare_parameter("pitch_limit", 0.3).value  # [rad]
        self.smoothing = self.declare_parameter(
            "smoothing", 0.1
        ).value  # 0..1, larger = faster
        self.min_dist = self.declare_parameter("min_dist", 0.3).value  # [m]
        self.max_dist = self.declare_parameter("max_dist", 3.5).value  # [m]
        self.max_abs_z = self.declare_parameter(
            "max_abs_z", 1.0
        ).value  # [m] in pelvis frame
        self.deadband = self.declare_parameter("deadband", 0.02).value  # [rad]
        self.timeout = self.declare_parameter(
            "timeout", 1.0
        ).value  # [s] without detection

        self.client = ActionClient(
            self, FollowJointTrajectory, f"/{controller}/follow_joint_trajectory"
        )
        self.get_logger().info(f"Waiting for {controller} ...")
        self.client.wait_for_server()

        self.latest = {}  # /joint_states has several publishers, so merge them
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10)
        self.create_subscription(
            DetectionArray, "/yolo/cam0/detections_3d", self.on_detections, 10
        )

        self.pose_period = self.declare_parameter("pose_period", 30.0).value  # [s]
        self.arm_speed = self.declare_parameter("arm_speed", 0.5).value  # [rad/s]
        self.speech_pub = self.create_publisher(String, "/robotsound_jp", 10)
        self.start = None
        self.arm_cmd = {}
        self.pose_index = -1
        self.speech_count = 0
        self.target = None  # (yaw, pitch) wanted
        self.cmd = None  # (yaw, pitch) last commanded
        self.last_seen = None
        self.create_timer(0.1, self.on_timer)  # 10 Hz
        self.get_logger().info("Tracking started")

    def on_joint_states(self, msg):
        self.latest.update(zip(msg.name, msg.position))

    def on_detections(self, msg):
        # nearest person (by horizontal distance in the pelvis frame)
        best = None
        for det in msg.detections:
            if det.class_name != "person":
                continue
            c = det.bbox3d.center.position
            dist = math.hypot(c.x, c.y)
            if det.bbox3d.frame_id != "pelvis":
                continue
            # drop implausible depth outliers (seen in the 1104 bag)
            if (
                not (self.min_dist <= dist <= self.max_dist)
                or abs(c.z) > self.max_abs_z
            ):
                continue
            if best is None or dist < best[0]:
                best = (dist, c)
        if best is None:
            return
        dist, c = best
        yaw = math.atan2(c.y, c.x)  # left is positive
        # waist pitch: positive = lean forward = look down
        pitch = -math.atan2(c.z - self.head_height, dist)
        self.target = (
            max(-self.yaw_limit, min(self.yaw_limit, yaw)),
            max(-self.pitch_limit, min(self.pitch_limit, pitch)),
        )
        self.last_seen = self.get_clock().now()
        self.get_logger().info(
            "person x=%.2f y=%.2f z=%.2f -> yaw %.2f pitch %.2f"
            % (c.x, c.y, c.z, self.target[0], self.target[1]),
            throttle_duration_sec=1.0,
        )

    def on_timer(self):
        if not all(n in self.latest for n in JOINT_NAMES):
            return
        now = self.get_clock().now()

        # --- pose switching every pose_period seconds ---
        if self.start is None:
            self.start = now
            self.arm_cmd = {n: self.latest[n] for n in ARM_JOINTS}
            self.cmd = (
                self.latest["waist_yaw_joint"],
                self.latest["waist_pitch_joint"],
            )
        index = int((now - self.start).nanoseconds * 1e-9 // self.pose_period) % len(
            POSES
        )
        if index != self.pose_index:
            self.pose_index = index
            self.get_logger().info(f"Pose: {POSES[index][0]}")
            phrase = PHRASES[self.speech_count % len(PHRASES)]
            self.speech_count += 1
            self.speech_pub.publish(String(data=phrase))
            self.get_logger().info(f"Say: {phrase}")
        _, arms, bow = POSES[index]

        # arms move toward the pose with a speed limit
        step = self.arm_speed * 0.1
        for n in ARM_JOINTS:
            diff = arms.get(n, 0.0) - self.arm_cmd[n]
            self.arm_cmd[n] += max(-step, min(step, diff))

        # --- head tracking (waist yaw / pitch) ---
        yaw, pitch = self.cmd
        tracking = self.target is not None and (now - self.last_seen) <= Duration(
            seconds=self.timeout
        )
        if tracking:  # person lost: keep the last yaw
            print("currently tracing")
            ny = yaw + self.smoothing * (self.target[0] - yaw)
            if abs(ny - yaw) >= self.deadband:
                yaw = ny
        # pitch = tracking pitch (if any) + bow of the current pose
        goal_pitch = (self.target[1] if tracking else 0.0) + bow
        np_ = pitch + self.smoothing * (goal_pitch - pitch)
        if abs(np_ - pitch) >= self.deadband * 0.25:
            pitch = np_
        self.cmd = (yaw, pitch)

        positions = {n: self.latest[n] for n in JOINT_NAMES}
        positions.update(self.arm_cmd)
        positions["waist_yaw_joint"] = yaw
        positions["waist_pitch_joint"] = pitch

        point = JointTrajectoryPoint()
        point.positions = [positions[n] for n in JOINT_NAMES]
        point.time_from_start = Duration(seconds=0.3).to_msg()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        goal.trajectory.points = [point]
        # a new goal replaces the running one
        self.client.send_goal_async(goal)


def main(args=None):
    rclpy.init(args=args)
    node = HeadTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
