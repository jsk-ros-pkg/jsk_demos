#!/usr/bin/env python3

import time
import rclpy
import cv2
import numpy as np 

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    qos_profile_sensor_data
)
from tf2_ros import Buffer, TransformListener

from sensor_msgs.msg import Image as ROSImage,CameraInfo,CompressedImage

from .config import RecogRobotConfig,HandRobotConfig,ArmRobotConfig,BaseRobotConfig,RecogData,RealRobotConfig,RecogData,RobotStatus,StatusParameter,SequenceStep,get_target_pixel
from .recognition import Recognition
from .hand_control import HandController
from .arm_control import ArmController
from .base_control import BaseController
from .sequence import SequenceManager
from .voice import Speak

class GiftTaskNode(Node):
    def __init__(self):
        super().__init__('g1_gift_task')
        camera_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST
        )
        self.show_mode()
        self.status = RobotStatus.SEARCH
        self.recognition = Recognition(self.show_log, self.status)
        self.hand_controller = HandController(self.show_log, self)
        self.arm_controller = ArmController(self.show_log, self)
        self.base_controller = BaseController(self.show_log, self)
        self.sequence = SequenceManager(self.arm_controller,self.hand_controller, self.base_controller, self.show_log,self.start_find_gift,self.update_find_gift)
        #self.speaker = Speak(self)
        self.recog_result: RecogData = None
        self.recog_timer = self.create_timer

        self.depth_image_msg = None
        self.image_msg = None
        self.image_info_msg = None
        self.recognition_data: RecogData = None

        self.subscriptions_depth = self.create_subscription(CompressedImage, '/head_camera/d435/depth/image_rect_raw/compressedDepth', self.get_depth_image, qos_profile_sensor_data)
        self.subscriptions_image = self.create_subscription(CompressedImage, '/head_camera/d435/color/image_raw/compressed', self.get_image, camera_qos)
        self.subscriptions_image_info = self.create_subscription(CameraInfo, '/head_camera/d435/color/camera_info', self.get_image_info, qos_profile_sensor_data)


        #self.recognition_timer = self.create_timer(RecogRobotConfig.recog_interval, self.recog_timer_callback)
        #self.status_timer = self.create_timer(RealRobotConfig.status_execute_timer_interval,self.status_callback)
        self.control_phase ="RECOGNIZE"
        self.phase_deadline = 0.0 
        self.recognition_wait_sec = 0.5
        self.move_duration_sec = 0.8
        # 50msごとに実行フェーズを監視
        self.control_timer = self.create_timer(0.05, self.control_callback)
        #self.control_timer = self.create_timer(0.05, lambda: None)

        self.last_logged_status = None


        self.action_watchdog_timer = self.create_timer(0.1,self.check_action_timeout)


        self.status_stop_timer:float = 0.0
        self.near_approach_count:int = 0
        self.can_go_table: bool = False
        self.final_approach_spin_once = False

        self.near_sequence_started = False
        self.near_sequence_finished = False

        self.last_image_time = None
        self.last_depth_time = None
        self.last_camera_info_time = None
        self.camera_ready_once = False

        self.was_near_bag = False

        self.has_ever_near_count = 0
        self.was_near_gift = False
        self.was_aligned = False

        self.find_gift_phase = "RECOGNIZE"
        self.find_gift_deadline = 0.0
        self.find_gift_start_time = None

        if RealRobotConfig.debug_mode:
            self.cap = cv2.VideoCapture(RealRobotConfig.debug_camera_id)
            if not self.cap.isOpened():
                raise RuntimeError("Webカメラを開けません")

        #self.speaker.speak("こんにちは")
        self.last_valid_bag_distance = None
        self.last_valid_bag_time = None
        self.bag_retreat_count = 0
        self.bag_retreat_limit = 2

    def get_depth_image(self, msg):
        if "16UC1" not in msg.format or "rvl" in msg.format.lower():
            self.get_logger().error(f"未対応のDepth形式: {msg.format}")
            return
        # 圧縮Depth固有の12byteのヘッダーを除去
        compressed = np.frombuffer(
            bytes(msg.data)[12:],
            dtype=np.uint8
        )
        # PNGを16bit深度画像に復元
        depth = cv2.imdecode(
            compressed,
            cv2.IMREAD_UNCHANGED
        )
        if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
            self.get_logger().error("Depth画像の復元に失敗")
            return
        # 既存のROSImage形式に変換
        depth_msg = ROSImage()
        depth_msg.header = msg.header
        depth_msg.height = depth.shape[0]
        depth_msg.width = depth.shape[1]
        depth_msg.encoding = "16UC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = depth.shape[1] * 2
        depth_msg.data = depth.astype("<u2", copy=False).tobytes()
        self.depth_image_msg = depth_msg
        self.last_depth_time = time.monotonic()
        self.get_logger().info(
            f"Depth画像受信: {len(msg.data)} bytes",
            throttle_duration_sec=1.0
        )

    def get_image(self, msg):
        self.image_msg = msg
        self.last_image_time = time.monotonic()
        if self.status is not RobotStatus.GRASP:
            self.get_logger().info("RGB画像を受信しました",throttle_duration_sec=1.0)

    def get_image_info(self, msg):
        self.image_info_msg = msg
        self.last_camera_info_time = time.monotonic()

    def check_camera_timeout(self):
        now = time.monotonic()
        if RealRobotConfig.debug_mode:
            return (
                self.last_image_time is not None
                and self.image_info_msg is not None
                and now - self.last_image_time
                <= RecogRobotConfig.camera_timeout_sec
            )
        if self.last_image_time is None:
            self.show_log("RGB画像未受信", "warn")
            return False
        if self.last_depth_time is None:
            self.show_log("Depth画像未受信", "warn")
            return False
        if self.image_info_msg is None:
            self.show_log("CameraInfo未受信", "warn")
            return False
        image_elapsed = now - self.last_image_time
        depth_elapsed = now - self.last_depth_time
        if image_elapsed > RecogRobotConfig.camera_timeout_sec:
            self.show_log(
                f"RGB timeout: {image_elapsed:.3f} sec",
                "error"
            )
            return False
        if depth_elapsed > RecogRobotConfig.depth_timeout_sec:
            self.show_log(
                f"Depth timeout: {depth_elapsed:.3f} sec",
                "error"
            )
            return False
        return True

    def show_log(self, message, level="debug"):
        logger = self.get_logger()
        if level == "info":
            logger.info(message)
        elif RealRobotConfig.show_debug == False and level == "debug":
            logger.debug(message)
        elif level == "warn":
            logger.warning(message)
        elif level == "error":
            logger.error(message)
            #self.speaker.speak(message)
        elif RealRobotConfig.show_debug == True and level=="debug":
            logger.info(message)
        else:
            logger.debug(message)


    def recog_timer_callback(self, target = "Bag"):
        if RealRobotConfig.get_camera == False:
            return
        self.show_log("recog_timerが動いています")
        if RealRobotConfig.debug_mode:
            ret, frame = self.cap.read()

            if not ret:
                self.recognition_data = None
                self.emergency_stop("Webカメラの画像取得失敗")
                return
            ok, encoded = cv2.imencode(".jpg", frame)
            if not ok:
                return
            self.image_msg = CompressedImage()
            self.image_msg.format = "jpeg"
            self.image_msg.data = encoded.tobytes()

            self.image_info_msg = CameraInfo()
            self.image_info_msg.width = frame.shape[1]
            self.image_info_msg.height = frame.shape[0]
            self.last_image_time = time.monotonic()
            self.last_camera_info_time = self.last_image_time
        result = self.recognition.recog_processor(self.image_info_msg,self.image_msg,self.depth_image_msg, self.status,target = target)
        if result is None:
            self.recognition_data = None
            self.base_controller.stop()
            return
        self.recognition_data = result

    def status_log(self):
            if self.last_logged_status != self.status:
                self.show_log(f"現在のstatus: {self.status}")
                self.last_logged_status = self.status
            if self.status == RobotStatus.NEAR_APPROACH or self.status == RobotStatus.FINAL_APPROACH:
                self.show_log(f"near_approach_count: {self.near_approach_count}")

    def show_mode(self):
        self.get_logger().info("現在のプログラム起動構成を表示します")
        self.get_logger().info(f"ハンド操作: {RealRobotConfig.move_hand}")
        self.get_logger().info(f"アーム操作: {RealRobotConfig.move_arm}")
        self.get_logger().info(f"足回り操作: {RealRobotConfig.move_base}")
        self.get_logger().info(f"カメラ起動: {RealRobotConfig.get_camera}")
        self.get_logger().info(f"debug表示: {RealRobotConfig.show_debug}")
        self.get_logger().info(f"rosbag取得: {RealRobotConfig.get_rosbag}")
        self.get_logger().info(f"simモード: {RealRobotConfig.sim}")
        self.get_logger().info(f"画像debugモード: {RealRobotConfig.debug_mode}")
        self.get_logger().info(f"手動操作モード: {RealRobotConfig.manual_arm_mode}")

    def reset_task(self):
        self.can_go_table = False
        self.near_sequence_started = False
        self.near_sequence_finished = False
        self.near_approach_count = 0
        self.sequence.reset()

    def change_status(self, new_status):
        if self.status == new_status:
            return
        old_status = self.status
        self.status = new_status
        self.show_log(f"Status: {old_status.name} -> {new_status.name}","info")

        if new_status == RobotStatus.NEAR_APPROACH:
            self.near_sequence_started = False
            self.near_sequence_finished = False
        elif new_status == RobotStatus.GRASP:
            self.sequence.set_sequence(SequenceStep.GRASP_SEQUENCE)

    def is_near_hysteresis(self, distance, threshold, was_near):
        if distance is None or distance < 0:
            return False
        mergin = StatusParameter.approach_hysteresis

        if was_near:
            return distance < threshold + mergin
        else:
            return distance <=threshold - mergin

    def check_aligned_hysteresis(self, pixel_x, image_width, target="Bag"):
        if pixel_x is None or pixel_x < 0:
            self.was_aligned = False
            return False
        target_x = get_target_pixel(image_width, target)
        error = abs(pixel_x - target_x)
        if self.was_aligned:
            aligned = error < (StatusParameter.align_pixel + StatusParameter.align_hysteresis_pixel)
        else:
            aligned = error < StatusParameter.align_pixel
        self.was_aligned = aligned
        return aligned

    def status_changer(self):
        # ① 動作中・終了・エラー状態は変更しない
        if self.status in (RobotStatus.GRASP, RobotStatus.DONE, RobotStatus.ERROR):
            return
        # NEAR_APPROACHの準備シーケンス実行中
        if (self.status == RobotStatus.NEAR_APPROACH and self.near_sequence_started and not self.near_sequence_finished):
            return
        # ② 認識データの確認
        if self.recognition_data is None:
            return
        if self.image_info_msg is None:
            return
        
        gift_distance = self.recognition_data.gift_position
        bag_distance = self.recognition_data.bag_position
        pixel_x = self.recognition_data.pixel_average
        # Depth取得失敗
        if bag_distance is None:
            self.show_log("Depthによる距離計測に失敗しました","warn")
            return
        else:
            self.show_log("Depthで距離がとれています")
        # ③ NEAR_APPROACH用カウンタ
        if self.status in (RobotStatus.NEAR_APPROACH,RobotStatus.FINAL_APPROACH):
            self.near_approach_count += 1
            self.has_ever_near_count += 1
        else:
            self.near_approach_count = max(0,self.near_approach_count - 1)
        # ④ ヒステリシス付き距離判定
        self.was_near_bag = self.is_near_hysteresis(bag_distance,StatusParameter.approarch_distance,self.was_near_bag)
        near = self.was_near_bag
        if near:
            self.has_ever_near_count += 1
        # bag未検出
        if bag_distance == -1.0:
            self.base_controller.stop()
            self.was_aligned = False
            self.was_near_bag = False
            if self.near_sequence_started or self.can_go_table:
                self.change_status(RobotStatus.APPROACH)
                return
            self.change_status(RobotStatus.SEARCH)
            return
        # 近づきすぎた場合は位置合わせよりも後退を優先
        if 0.0 < bag_distance < 0.5:
            self.change_status(RobotStatus.APPROACH)
            return
        # ⑥ 位置合わせ判定
        aligned = self.check_aligned_hysteresis(pixel_x,self.image_info_msg.width, target = "Bag")
        if not aligned:
            self.change_status(RobotStatus.ALIGN)
            return
        # ⑧ 遠距離
        if not near:
            self.change_status(RobotStatus.APPROACH)
            return
        # ⑨ 近距離準備
        # ⑨ 近距離準備
        self.change_status(RobotStatus.NEAR_APPROACH)
        return

    def emergency_stop(self, reason):
        if self.status == RobotStatus.ERROR:
            return
        self.show_log(f"緊急停止: {reason}","error")
        self.change_status(RobotStatus.ERROR)
        self.base_controller.stop()
        if self.arm_controller.is_moving:
            self.arm_controller.cancel_goal()
        for side in ("right", "left"):
            if self.hand_controller.is_moving[side]:
                self.hand_controller.cancel_goal(side)

    def close(self):
        self.show_log("ロボットの終了処理を開始します", "info")
        # 通常のタイマーを停止
        for timer in (self.control_timer,self.action_watchdog_timer):
            timer.cancel()
        # Baseを停止
        self.base_controller.stop()
        self.show_log("終了処理が完了しました", "info")

    def is_near(self, distance, threshold):
        return (distance is not None and distance >= 0.0 and distance <= threshold)

    def status_callback(self):
        if self.status == RobotStatus.ERROR or self.status == RobotStatus.DONE:
            self.base_controller.stop()
            return

        camera_required = self.status in (
            RobotStatus.SEARCH,
            RobotStatus.BAG_APPROACH,
            RobotStatus.ALIGN,
            RobotStatus.APPROACH,
            RobotStatus.NEAR_APPROACH,
            RobotStatus.FINAL_APPROACH
        )

        if camera_required:
            camera_ok = self.check_camera_timeout()
            if camera_ok:
                self.camera_ready_once = True
            else:
                self.base_controller.stop()
                if self.camera_ready_once:
                    self.emergency_stop("動作中にカメラ通信が途絶えました")
                else:
                    self.show_log("カメラの初期受信を待っています","warn")
                return
    
        self.show_log("status_callbackが動いています")
        # GRASP中のBase制御はSequenceManagerに任せる
        if self.status != RobotStatus.GRASP:
            self.base_controller.stop()
        if self.recognition_data == None and self.status not in (RobotStatus.GRASP,RobotStatus.DONE):
            self.show_log("画像認識結果がないのでstatus変化はおきません","warn")
            return


        if self.status == RobotStatus.ERROR:
            self.base_controller.stop()
            return
        self.status_log()
        bag_position = None

        if self.status != RobotStatus.GRASP and not (
            self.status == RobotStatus.NEAR_APPROACH
            and self.near_sequence_started
        ):
            bag_position = self.recognition_data.bag_position
            # 正常な距離を取得できた場合
            if bag_position is not None and bag_position > 0.0:
                self.last_valid_bag_distance = bag_position
                self.last_valid_bag_time = time.monotonic()
                self.bag_retreat_count = 0

            # Bagを見失った、またはDepth取得失敗
            elif bag_position is None or bag_position == -1.0:
                was_close = (
                    self.last_valid_bag_distance is not None
                    and self.last_valid_bag_distance <= 0.7
                    and self.last_valid_bag_time is not None
                    and time.monotonic() - self.last_valid_bag_time <= 8.0
                )
                # 近距離で見失った場合のみ後退
                if (
                    was_close
                    and self.bag_retreat_count < self.bag_retreat_limit
                ):
                    self.bag_retreat_count += 1
                    self.show_log(
                        f"近距離でBagを見失ったため後退します "
                        f"({self.bag_retreat_count}/{self.bag_retreat_limit})",
                        "warn"
                    )
                    self.change_status(RobotStatus.APPROACH)
                    self.base_controller.move(
                        -BaseRobotConfig.walk_speed,
                        0.0, 0.0, 0.0, 0.0, 0.0
                    )
                    return
                # Depth取得失敗の場合は停止して再認識
                if bag_position is None:
                    self.base_controller.stop()
                    return
                # Bag未検出の場合は既存の状態遷移に任せる
            
        self.status_changer()

        if self.status == RobotStatus.SEARCH:
            self.base_controller.move(0.0, 0.0, 0.0, 0.0, 0.0, rz = BaseRobotConfig.rotate_speed if self.recognition_data.last_see_direction - self.image_info_msg.width/2 < 0 else -1.0 * BaseRobotConfig.rotate_speed)
        elif self.status == RobotStatus.BAG_APPROACH:
            self.base_controller.move(BaseRobotConfig.walk_speed, 0.0, 0.0, 0.0, 0.0, 0.0)
        elif self.status == RobotStatus.ALIGN:
            target_x = get_target_pixel(self.image_info_msg.width, target="Bag")
            pixel_x = self.recognition_data.pixel_average
            rz = (BaseRobotConfig.rotate_speed if pixel_x < target_x else -BaseRobotConfig.rotate_speed)
            self.base_controller.move(0.0, 0.0, 0.0, 0.0, 0.0, rz=rz)
        elif self.status in (RobotStatus.APPROACH,RobotStatus.FINAL_APPROACH):
            if bag_position > 0.6:
                speed = BaseRobotConfig.walk_speed

            elif 0.0 < bag_position <= 0.6:
                speed = -BaseRobotConfig.walk_speed

            else:
                speed = 0.0

            self.base_controller.move(
                speed, 0.0, 0.0, 0.0, 0.0, 0.0
            )
            return
        elif self.status == RobotStatus.NEAR_APPROACH:
            if not self.near_sequence_started:
                if self.near_approach_count < StatusParameter.near_approach_end_threshold:
                    return
                self.sequence.set_sequence(SequenceStep.NEAR_APPROACH_SEQUENCE)
                self.near_sequence_started = True
                self.show_log("近距離接近の準備動作を開始します","info")
            if not self.near_sequence_finished:
                self.sequence.update()
                if self.sequence.failed:
                    self.emergency_stop("NEAR_APPROACHの準備動作に失敗しました")
                    return
                if self.sequence.finished:
                    self.near_sequence_finished = True
            if self.near_sequence_finished:
                self.base_controller.stop()
                self.change_status(RobotStatus.GRASP)
                return
        elif self.status == RobotStatus.GRASP:
            self.sequence.update()
            if self.sequence.finished:
                self.show_log("すべての処理が終了しました","info")
                self.change_status(RobotStatus.DONE)
            elif self.sequence.failed:
                self.emergency_stop("腕の制御実行に失敗しました")
                return
        elif self.status == RobotStatus.DONE:
            self.show_log("すべての処理を終了しています")
            return

    def check_action_timeout(self):
        now = time.monotonic()
        # Arm
        arm = self.arm_controller
        if arm.is_moving and arm.goal_start_time is not None:
            if now - arm.goal_start_time > ArmRobotConfig.action_timeout_sec:
                self.emergency_stop("Arm Action timeout")
                return
        # Hand
        hand = self.hand_controller
        for side in ("right", "left"):
            start = hand.goal_start_time[side]
            if hand.is_moving[side] and start is not None:
                if now - start > HandRobotConfig.action_timeout_sec:
                    self.emergency_stop(f"{side} Hand Action timeout")
                    return


    def control_callback(self):
        now = time.monotonic()
        # ERROR / DONE
        if self.status in (RobotStatus.ERROR, RobotStatus.DONE):
            self.base_controller.stop()
            return
        # GRASP中は既存のSequenceManagerに任せる
        if self.status == RobotStatus.GRASP:
            self.status_callback()
            return
        # NEAR_APPROACH and FINAL_APPROACHのシーケンス中も継続して更新
        if ((self.status == RobotStatus.NEAR_APPROACH) and self.near_sequence_started and not self.near_sequence_finished):
            self.status_callback()
            return

        # ① 画像認識
        if self.control_phase == "RECOGNIZE":
            self.base_controller.stop()
            self.recog_timer_callback(target = "Bag")
            if self.status == RobotStatus.ERROR:
                return
            self.control_phase = "WAIT"
            self.phase_deadline = time.monotonic() + self.recognition_wait_sec

        # ② 認識結果が出てから1秒待つ
        elif self.control_phase == "WAIT":
            if now < self.phase_deadline:
                return
            if self.recognition_data is None:
                self.base_controller.stop()
                self.control_phase = "RECOGNIZE"
                return
            # 状態遷移と速度指令を実行
            self.status_callback()
            if self.status == RobotStatus.ERROR:
                return
            self.control_phase = "MOVE"
            self.phase_deadline = time.monotonic() + self.move_duration_sec
            
        # ③ self.move_duration_sec秒間移動したら停止
        elif self.control_phase == "MOVE":
            if now < self.phase_deadline:
                return
            self.base_controller.stop()
            # 次の認識へ
            self.control_phase = "RECOGNIZE"

    def start_find_gift(self):
        self.base_controller.stop()
        self.find_gift_phase = "RECOGNIZE"
        self.find_gift_deadline = 0.0
        self.find_gift_start_time = time.monotonic()
        self.recognition_data = None
        # bagの最終認識方向を引き継がない
        self.recognition.last_see_direction = (self.image_info_msg.width / 2 if self.image_info_msg is not None else 0.0)
        self.show_log("giftへの自動接近を開始します", "info")

    def update_find_gift(self):
        now = time.monotonic()
        if self.status == RobotStatus.ERROR:
            self.base_controller.stop()
            return "FAILED"
        # タイムアウト
        if (now - self.find_gift_start_time > StatusParameter.gift_search_timeout):
            self.base_controller.stop()
            self.show_log("gift探索タイムアウト", "error")
            return "FAILED"
        # カメラ通信確認
        if not self.check_camera_timeout():
            self.base_controller.stop()
            return "FAILED"
        # ① 画像認識
        if self.find_gift_phase == "RECOGNIZE":
            self.base_controller.stop()
            self.recognition_data = None
            self.recog_timer_callback(target="Gift")
            if self.status == RobotStatus.ERROR:
                return "FAILED"
            if self.recognition_data is None:
                return "RUNNING"
            self.find_gift_phase = "WAIT"
            self.find_gift_deadline = (time.monotonic() + self.recognition_wait_sec)
            return "RUNNING"
        # ② 停止後に移動方向を決定
        elif self.find_gift_phase == "WAIT":
            if now < self.find_gift_deadline:
                return "RUNNING"
            data = self.recognition_data
            if data is None:
                self.base_controller.stop()
                self.find_gift_phase = "RECOGNIZE"
                return "RUNNING"
            distance = data.gift_position
            pixel_x = data.pixel_average
            center_x = self.image_info_msg.width / 2
            target_x = get_target_pixel(self.image_info_msg.width, target="Gift")
            rotate_speed = BaseRobotConfig.rotate_speed
            # giftが見つからない場合は旋回
            if distance == -1.0:
                rz = (rotate_speed if data.last_see_direction <= center_x else -rotate_speed)
                self.base_controller.move(0.0, 0.0, 0.0, 0.0, 0.0, rz)
            # Depth取得失敗
            elif distance is None or distance <= 0.0:
                self.base_controller.stop()
                self.find_gift_phase = "RECOGNIZE"
                return "RUNNING"
            # giftが画面中央にない
            elif abs(pixel_x - target_x) > StatusParameter.align_pixel:
                rz = (rotate_speed if pixel_x < target_x else -rotate_speed)
                self.base_controller.move(0.0, 0.0, 0.0, 0.0, 0.0, rz)
            # giftが中央にあり、目標距離に到達
            elif distance <= StatusParameter.target_distance:
                self.base_controller.stop()
                self.show_log("giftへの接近が完了しました","info")
                return "FINISHED"
            # giftが中央にあるので前進
            else:
                self.base_controller.move(
                    BaseRobotConfig.walk_speed, 0.0, 0.0, 0.0, 0.0, 0.0)
            self.find_gift_phase = "MOVE"
            self.find_gift_deadline = (time.monotonic() + BaseRobotConfig.manual_move_duration)
            return "RUNNING"

        # ③ 一定時間移動したら停止
        elif self.find_gift_phase == "MOVE":
            if now < self.find_gift_deadline:
                return "RUNNING"
            self.base_controller.stop()
            self.find_gift_phase = "RECOGNIZE"
            return "RUNNING"
        self.base_controller.stop()
        return "FAILED"




def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GiftTaskNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().warning("Ctrl+Cが入力されました")
    except Exception as e:
        if node is not None:
            node.get_logger().error(f"予期しないエラー: {e}")
        raise
    finally:
        if node is not None:
            try:
                node.close()
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()