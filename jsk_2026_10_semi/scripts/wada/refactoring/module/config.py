#!/usr/bin/env python3

from dataclasses import dataclass
from typing import Optional
from enum import Enum, auto
from module.pose import UpperBodyPose as Pose

#変数関連をまとめるpythonファイル


@dataclass
class RealRobotConfig:
    move_hand: bool = True
    move_arm: bool = True
    move_base: bool = True
    get_camera: bool = True
    show_debug: bool = False
    get_rosbag: bool = False
    sim: bool = True
    debug_mode: bool = False
    speak_mode: bool = False
    debug_camera_id: int = 0   
    status_execute_timer_interval: float = 0.5
    manual_arm_mode: bool = True
    manual_base_mode: bool = True

class StepType(Enum):
    ARM = auto()
    HAND = auto()
    WAIT = auto()
    BASE = auto()
    MANUAL = auto()
    MANUAL_BASE = auto()
    FIND_GIFT = auto()

class SequenceStep:
    NEAR_APPROACH_SEQUENCE = [
    (StepType.HAND, "right", "close"),
    (StepType.HAND, "left", "close"),
    (StepType.ARM, Pose.bag_approach(1.5)),
    (StepType.WAIT,1.0),
    ]
    BAG_LEVEL = 1.5
    GIFT_LEVEL = 1.5
    GRASP_SEQUENCE = [
        (StepType.HAND, "right", "open"),
        (StepType.HAND, "left", "open"),
        (StepType.ARM, Pose.bag_approach(1.5)),
        (StepType.WAIT, 1.0),
        (StepType.ARM, Pose.bag_catch(1.5)),
        (StepType.WAIT, 1.0),
        (StepType.ARM, Pose.bag_catch(1.5)),
        (StepType.WAIT, 1.0),
        (StepType.BASE, -0.6, 1.0),
        (StepType.WAIT, 1.0),
        (StepType.ARM, Pose.bag_down()),
        (StepType.WAIT, 1.0),
        (StepType.BASE, 0.6, 1.0),
        (StepType.WAIT, 1.0),
        (StepType.ARM, Pose.gift_approach(min(max(1.0,1.5),2.0))),
        (StepType.WAIT, 1.0),
        (StepType.ARM, Pose.gift_sweep(min(max(1.0,1.5),2.0))),
        (StepType.WAIT, 1.0),
        (StepType.ARM, Pose.gift_drop(min(max(1.0,1.5),2.0))),
        (StepType.WAIT, 1.0),
        (StepType.ARM, 0),
        (StepType.HAND, "right", "close"),
        (StepType.HAND, "left", "close"),
    ]
    STABLE_SEQUENCE = [
        (StepType.HAND, "right", "close"),
        (StepType.HAND, "left", "close"),
        (StepType.ARM, 0),
    ]
    ARM_CHECK_SEQUENCE = []
    GIFT_LEVEL = 1.5
    ARM_CHECK_SEQUENCE.append((StepType.HAND, "right", "open"))
    ARM_CHECK_SEQUENCE.append((StepType.HAND, "left", "open"))
    for level in [1.0, 1.5, 2.0, 2.5, 3.0]:
        ARM_CHECK_SEQUENCE.extend([
            (StepType.ARM, Pose.bag_approach(level)),
            (StepType.WAIT, 1.0),
            (StepType.ARM, Pose.bag_catch(level)),
            (StepType.WAIT, 1.0),
            (StepType.ARM, Pose.bag_catch(level)),
            (StepType.WAIT, 1.0),
            (StepType.BASE, -0.6, 1.0),
            (StepType.WAIT, 1.0),
            (StepType.ARM, Pose.bag_down()),
            (StepType.WAIT, 1.0),
            (StepType.BASE, 0.6, 1.0),
            (StepType.WAIT, 1.0),
            (StepType.ARM, Pose.gift_approach(min(max(1.0,level),2.0))),
            (StepType.WAIT, 1.0),
            (StepType.ARM, Pose.gift_sweep(min(max(1.0,level),2.0))),
            (StepType.WAIT, 1.0),
            (StepType.ARM, Pose.gift_drop(min(max(1.0,level),2.0))),
            (StepType.WAIT, 1.0),
        ])
    ARM_CHECK_SEQUENCE.append((StepType.HAND, "right", "close"))
    ARM_CHECK_SEQUENCE.append((StepType.HAND, "left", "close"))
    ARM_CHECK_SEQUENCE.append((StepType.ARM, 0))

class RobotStatus(Enum):
    SEARCH = auto()
    BAG_APPROACH = auto()
    ALIGN = auto()
    APPROACH = auto()
    NEAR_APPROACH = auto()
    FINAL_APPROACH = auto()
    #RAISE_HAND = auto()
    GRASP = auto()
    DONE = auto()
    ERROR = auto()

@dataclass
class StatusParameter:
    align_pixel: int = 40
    approarch_distance: float = 0.9
    target_distance: float = 0.3
    # 追加
    approach_hysteresis: float = 0.2
    align_hysteresis_pixel: int = 5

    #near_approach_threshold: int = 5
    near_approach_end_threshold: int = 5
    status_change_timer_interval:float = 0.2

    bag_align_offset_pixel: float = -120.0
    gift_align_offset_pixel: float = 120.0

    gift_search_timeout: float = 30.0



@dataclass
class DebugConfig:
    gift_distance: float = 2.0
    bag_distance: float = 2.0
    arm_duration: float = 1.5
    hand_duration: float = 0.5

@dataclass
class RecogRobotConfig:
    recog_model_path: str ='/home/mech-user/semi_ws/best.pt'
    recog_min_confidence: float = 0.15
    camera_image_info_topic: str ='/head_camera/d435/color/camera_info'
    camera_image_topic: str='/head_camera/d435/color/image_raw/compressed'
    camera_depth_topic: str='/head_camera/d435/depth/image_rect_raw/compressedDepth'
    recog_interval: float = 0.5
    depth_min_distance: float = 100 #[mm]
    depth_max_distance: float = 3000 #[mm]
    pixel_smoothing_threshold: int = 60
    pixel_average_count: int = 10
    tracker: str = 'botsort.yaml'
    camera_timeout_sec: float =15.0
    depth_timeout_sec: float = 5.0
    camera_info_timeout_sec: float = 5.0
    show_alignment_guides: bool = True

@dataclass
class HandRobotConfig:
    hand_RIGHT_JOINTS = [
        "R_thumb_proximal_yaw_joint",
        "R_thumb_proximal_pitch_joint",
        "R_index_proximal_joint",
        "R_middle_proximal_joint",
        "R_ring_proximal_joint",
        "R_pinky_proximal_joint",
    ]
    hand_LEFT_JOINTS = [
        "L_thumb_proximal_yaw_joint",
        "L_thumb_proximal_pitch_joint",
        "L_index_proximal_joint",
        "L_middle_proximal_joint",
        "L_ring_proximal_joint",
        "L_pinky_proximal_joint",
    ]
    hand_OPEN_POSITIONS = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    hand_CLOSED_POSITIONS = [0.3, 0.6, 1.7, 1.7, 1.7, 1.7]
    right_action_topic: str ="/right_hand_controller/follow_joint_trajectory"
    left_action_topic: str ="/left_hand_controller/follow_joint_trajectory"
    move_time: float=0.5
    server_timeout_sec: float=10.0
    interval: float = 0.05
    action_timeout_sec: float = 10.0

@dataclass
class ArmRobotConfig:
    arm_JOINT_NAMES = [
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
    interval: float= 0.05
    controller_topic_real: str = "gear_sonic_controller" #実機
    controller_topic_sim: str = "upper_body_controller"
    time_out_sec:float = 5.0
    action_timeout_sec:float = 10.0
    arm_move_time:float = 3.0
    alltarget = []
    #安全姿勢0
    alltarget.append({"waist_yaw_joint" :0.00,"waist_roll_joint" :0.00,"waist_pitch_joint" :-0.00,"left_shoulder_pitch_joint" :0.15,"left_shoulder_roll_joint" :0.42,"left_shoulder_yaw_joint" :-0.49,"left_elbow_joint" :1.14,"left_wrist_roll_joint" :-0.54,"left_wrist_pitch_joint" :0.11,"left_wrist_yaw_joint" :-0.21,"right_shoulder_pitch_joint" :0.14,"right_shoulder_roll_joint" :-0.24,"right_shoulder_yaw_joint" :-0.37,"right_elbow_joint" :1.25,"right_wrist_roll_joint" :-0.37,"right_wrist_pitch_joint" :0.14,"right_wrist_yaw_joint" :0.36})


@dataclass
class RecogData:
    gift_position: float = None # type: ignore
    bag_position: float = None # type: ignore
    pixel_average: float = None # type: ignore
    last_see_direction: float = None # type: ignore

@dataclass
class BaseRobotConfig:
    rotate_speed: float = 0.15
    walk_speed: float = 0.7
    rotate_speed_max: float = 0.5
    walk_speed_max: float = 1.2
    interval: float = 0.05

    manual_walk_speed: float = 0.3
    manual_rotate_speed: float = 0.1
    manual_move_duration: float = 0.5

def get_target_pixel(image_width, target: str) -> int:
    center_x = image_width / 2

    if target == "Bag":
        return int(center_x + StatusParameter.bag_align_offset_pixel)
    elif target == "Gift":
        return int(center_x + StatusParameter.gift_align_offset_pixel)
    else:
        raise ValueError(f"Unknown target: {target}")

