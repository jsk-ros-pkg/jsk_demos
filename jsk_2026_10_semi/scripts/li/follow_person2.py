#!/usr/bin/env python3
# 人跟随节点：
#   订阅 YOLO 的 3D 检测结果，锁定一个人，
#   通过 /cmd_vel 让机器人跟在这个人后面，
#   并在状态变化或距离不合适时通过 /robotsound_jp/text 说话。
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from yolo_msgs.msg import DetectionArray
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import String


class FollowPerson(Node):
    def __init__(self):
        super().__init__('follow_person')

        # ---------- 目标信息 ----------
        # 当前选择的人的跟踪编号
        self.target_id = None

        # 最近收到的目标位置：(x, y)
        self.target_position = None

        # 最近收到有效目标的时间
        self.last_seen = None

        # ---------- 订阅和发布 ----------
        # 订阅 YOLO 的 3D 检测结果（传感器数据用 sensor_data 的 QoS）
        self.subscription = self.create_subscription(
            DetectionArray,
            '/yolo/cam0/detections_3d',
            self.callback,
            qos_profile_sensor_data,
        )

        # 发布速度命令
        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10,
        )
        # 发给左右两只眼睛的视线
        self.eye_pubs = [
            self.create_publisher(Point, f'/{side}/eye_display/look_at', 10)
            for side in ('right', 'left')
        ]

        # 发给左右两只眼睛的表情
        self.eye_status_pubs = [
            self.create_publisher(String, f'/{side}/eye_display/eye_status', 10)
            for side in ('right', 'left')
        ]
        self.emotion = None  # 现在眼睛的表情
        self.happy_until = 0.0  # 到这个时间之前，眼睛保持开心
        
        # 发话用
        self.speech_pub = self.create_publisher(
            String,
            '/robotsound_jp/text',
            10,
        )

        # ---------- 状态和说话 ----------
        # 跟随状态：'idle' 还没开始跟 / 'following' 正在跟 / 'lost' 跟丢了
        self.state = 'idle'  # 还没开始跟
        self.last_speech_time = 0.0  # 上一次说话的时间（秒），用来限制说话间隔
        self.too_far = False  # 是否已经说过「速すぎ」（人离开太远）
        self.too_close = False  # 是否已经说过「近すぎ」（人靠得太近）

        # 每0.1秒执行一次控制计算
        self.timer = self.create_timer(0.1, self.control_loop)

        # ---------- 跟随的目标站位 ----------
        self.target_x = 1.6  # 希望人在机器人前方多远
        self.target_y = 0.0  # 希望人在机器人左边多远
        self.target_angle = math.atan2(self.target_y, self.target_x)  # 希望人所在的方向（rad）

        # ---------- 前进和后退 ----------
        self.min_safe_x = 0.3  # 人比这个还近就绝对不前进（m）
        self.min_linear = 0.25  # 前进时的最小速度 m/s
        self.max_linear = 0.5  # 前进时的最大速度 m/s
        self.turn_gain = 1.2  # 转向的比例：角度偏差（rad）× 这个数 = 转速
        self.max_angular = 0.4  # 跟随时转向的最大速度 rad/s
        self.back_x = 1.2  # 人比这个还近就后退
        self.back_speed = 0.3  # 后退速度 m/s

        # ---------- 跟丢后的处理 ----------
        self.reselect_timeout = 4.0  # 目标消失超过这么多秒，就重新选最近的人
        self.reid_distance = 0.5  # 新编号的人离上次位置这么近（m），就当成同一个人
        self.last_target_y = 0.0  # 最后一次看到人时的 y（正=左边，负=右边）
        self.search_speed = 0.35  # 找人时转圈的角速度 rad/s
        self.search_delay = 3.0  # 跟丢后先停着等，离最后看到人超过这么多秒才开始转圈
        self.max_search_time = 25.0  # 离最后看到人超过这么多秒就放弃找人（约转一圈多）

    # 每收到一帧检测结果就执行一次：挑出有效的人，找到锁定的目标，记下它的位置
    def callback(self, msg):
        people = []  # 这一帧里有效的人

        for d in msg.detections:
            # 只要「人」
            if d.class_name != 'person':
                continue
            # 置信度太低的不要
            if d.score < 0.7:
                continue
            # 只要以机器人 pelvis 为基准的坐标
            if d.bbox3d.frame_id != 'pelvis':
                continue

            p = d.bbox3d.center.position

            # 坐标里有 nan 或 inf 的不要
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                continue
            # 在机器人后面的不要
            if p.x <= 0.0:
                continue
            # 没有跟踪编号的不要
            if not d.id:
                continue

            people.append(d)

        # 还没选目标时，选择水平距离最近的人
        if self.target_id is None and people:
            nearest = min(
                people,
                key=lambda d: math.hypot(
                    d.bbox3d.center.position.x,
                    d.bbox3d.center.position.y,
                ),
            )
            self.target_id = nearest.id

        # 每2秒打印一次：收到几个检测、有效的人的编号、锁定的编号
        self.get_logger().info(
            f'received={len(msg.detections)}, '
            f'valid_ids={[d.id for d in people]}, '
            f'locked_id={self.target_id}',
            throttle_duration_sec=2.0,
        )

        # 在这一帧里寻找已选定的目标
        target = next(
            (d for d in people if d.id == self.target_id),
            None,
        )

        # 编号变了（跟踪器把同一个人当成了新的人）：
        # 如果有人站在上次位置附近，就改锁定这个人
        if target is None and people and self.target_position is not None:
            last_x, last_y = self.target_position
            nearest = min(
                people,
                key=lambda d: math.hypot(
                    d.bbox3d.center.position.x - last_x,
                    d.bbox3d.center.position.y - last_y,
                ),
            )
            p = nearest.bbox3d.center.position
            if math.hypot(p.x - last_x, p.y - last_y) < self.reid_distance:
                self.target_id = nearest.id
                target = nearest
        
        # 这一帧里没有目标
        # （是否真的丢了，交给 control_loop 里的 0.5 秒超时判断）
        if target is None:
            # 目标消失太久，放弃这个编号，下一帧重新选最近的人
            if (
                self.last_seen is not None
                and time.monotonic() - self.last_seen > self.reselect_timeout
            ):
                self.target_id = None
            return

        # 找到了目标：记下位置和时间
        p = target.bbox3d.center.position
        self.target_position = (p.x, p.y)
        self.last_seen = time.monotonic()
        self.last_target_y = p.y  # 跟丢时用来决定往哪边转

    def look_at_person(self, x, y):
        # 人相对于机器人正前方的角度（弧度），左正右负
        angle = math.atan2(y, x)
        # 角度换算成眼睛的偏移，并限制在 ±40 以内
        eye_x = max(-40.0, min(40.0, 65.0 * angle))
        msg = Point(x=-eye_x, y=0.0, z=0.0)
        for pub in self.eye_pubs:
            pub.publish(msg)

    # 切换眼睛的表情：和现在一样就不发
    def set_emotion(self, name):
        if name == self.emotion:
            return
        for pub in self.eye_status_pubs:
            pub.publish(String(data=name))
        self.emotion = name
            
    # 每0.1秒执行一次：根据目标位置算出速度并发布
    def control_loop(self):
        # 默认是停（这一轮谁都不改的话，发出去的就是零速）
        linear = 0.0
        angular = 0.0
        reason = 'no target'  # 这一轮的情况，用来打印和切换状态

        if self.target_position is not None and self.last_seen is not None:
            age = time.monotonic() - self.last_seen  # 目标数据是多少秒前的

            # 数据够新才用
            if age <= 0.5:
                x, y = self.target_position
                self.look_at_person(x, y)
                if self.state == 'following':  # 已经在跟了才检查距离，让「一緒に行きましょう」先说
                    self.check_distance(x)  # 太远就说「速すぎ」
                    self.check_too_close(x)  # 太近就说「近すぎ」

                distance_error = x - self.target_x  # 正=人太远，负=人太近
                angle_error = math.atan2(y, x) - self.target_angle  # 正=人偏左，负=人偏右

                self.get_logger().info(
                    f'x={x:.2f} m, y={y:.2f} m, '
                    f'bearing={math.degrees(math.atan2(y, x)):.1f} deg, '  # 人在机器人的哪个方向
                    f'angle_error={math.degrees(angle_error):.1f} deg',
                    throttle_duration_sec=1.0,
                )

                # 转向：角度偏差超过约3度就转，最快 max_angular
                if abs(angle_error) > 0.05:
                    angular = max(
                        -self.max_angular,
                        min(self.max_angular, self.turn_gain * angle_error),
                    )
                # 前进：人比目标远、不太近、方向偏差在45度以内
                if (
                    x > self.min_safe_x
                    and distance_error > 0.05
                    and abs(angle_error) < math.radians(45)
                ):
                    linear = max(
                        self.min_linear, min(self.max_linear, 2.0 * distance_error)
                    )
                # 后退：人比 back_x 还近
                elif x < self.back_x:
                    linear = -self.back_speed

                reason = 'tracking'
            else:
                reason = 'target data timeout'

        # 根据这一轮的情况切换状态（状态变了才会说话）
        if reason == 'tracking':
            self.set_state('following')
        elif self.state == 'following':
            self.set_state('lost')

        # 跟丢了
        if self.state == 'lost':
            lost_time = time.monotonic() - self.last_seen  # 离最后一次看到人过了几秒
            if lost_time < self.search_delay:
                # 刚跟丢：先停着等一下，人可能马上又出现
                linear = 0.0
                angular = 0.0
                reason = 'waiting'
            elif lost_time < self.max_search_time:
                # 原地朝人消失的那一边转
                direction = 1.0 if self.last_target_y >= 0.0 else -1.0
                linear = 0.0
                angular = direction * self.search_speed
                reason = 'searching'
            else:
                # 转了一圈多还没找到，放弃，停下来
                self.set_state('idle')
                reason = 'search timeout'

        # ---------- 眼睛 ----------
        if reason == 'tracking':
            # 刚找到人的 2 秒内开心，之后普通表情
            if time.monotonic() < self.happy_until:
                self.set_emotion('happy')
            else:
                self.set_emotion('normal')
        elif self.state == 'lost':
            # 跟丢了：难过的表情，左右来回看
            self.set_emotion('sad')
            t = time.monotonic()
            eye_x = 40.0 * math.sin(2.0 * math.pi * t / 2.0)  # 2 秒左右看一个来回
            msg = Point(x=eye_x, y=0.0, z=0.0)
            for pub in self.eye_pubs:
                pub.publish(msg)
        else:
            # 还没开始跟、或者找人放弃了：普通表情，看正中
            self.set_emotion('normal')
            self.look_at_person(1.0, 0.0)

        # 发布这一轮的速度命令（每轮只发这一条）
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.publisher.publish(cmd)

        self.get_logger().info(
            f'{reason}: linear.x={linear:.3f} m/s, '
            f'angular.z={angular:.3f} rad/s'
        )

    # 退出时发零速
    def stop_robot(self):
        try:
            for _ in range(3):
                self.publisher.publish(Twist())
                time.sleep(0.05)
        except Exception:
            pass

    # 说话：离上一次说话不到 min_interval 秒就不说
    # 返回值：真的说了是 True，没说是 False
    def speak(self, text, min_interval=3.0):
        now = self.get_clock().now().nanoseconds / 1e9  # 现在的时间（秒）
        if now - self.last_speech_time < min_interval:
            return False
        self.speech_pub.publish(String(data=text))
        self.last_speech_time = now
        return True

    # 切换状态，状态变了的时候说对应的话
    def set_state(self, new_state):
        if new_state == self.state:
            return  # 状态没变就不说
        if new_state == 'following':
            self.speak('一緒に行きましょう')
            self.happy_until = time.monotonic() + 2.0  # 开心 2秒
        elif new_state == 'lost':
            self.speak('どこにいますか？')
        self.state = new_state

    # 人比目标站位远 0.2 m 以上时说一次「速すぎ」，回到目标 +0.1 m 以内才能再说
    def check_distance(self, x):
        if not self.too_far and x > self.target_x + 0.2:
            if self.speak('はやいよ〜！'):
                self.too_far = True
        elif self.too_far and x < self.target_x + 0.1:
            self.too_far = False

    # 人靠得太近（比 back_x 近）时说一次「近すぎ」，退到 back_x + 0.1 m 以外才能再说
    def check_too_close(self, x):
        if not self.too_close and x < self.back_x:
            if self.speak('わわっ、近いよ〜！'):
                self.too_close = True
        elif self.too_close and x > self.back_x + 0.1:
            self.too_close = False


def main(args=None):
    # 不用 rclpy 自带的 Ctrl+C 处理，这样退出时还能发零速
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = FollowPerson()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()  # 先让机器人停下
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
