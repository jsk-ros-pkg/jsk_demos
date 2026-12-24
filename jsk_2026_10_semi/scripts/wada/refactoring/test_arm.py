#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node

from module.config import SequenceStep, RealRobotConfig
from module.arm_control import ArmController
from module.hand_control import HandController
from module.base_control import BaseController
from module.sequence import SequenceManager


class MoveStableNode(Node):
    def __init__(self):
        super().__init__("move_stable_node")
        self.arm = ArmController(self.show_log, self)
        self.hand = HandController(self.show_log, self)
        self.base = BaseController(self.show_log, self)
        self.sequence = SequenceManager(self.arm,self.hand,self.base,self.show_log)
        self.sequence.set_sequence(SequenceStep.ARM_CHECK_SEQUENCE)
        self.finished = False
        self.success = False
        # 0.1秒ごとにシーケンスを更新
        self.timer = self.create_timer(0.1, self.timer_callback)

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
        elif RealRobotConfig.show_debug == True and level=="debug":
            logger.info(message)
        else:
            logger.debug(message)

    def timer_callback(self):
        if self.finished:
            return
        self.sequence.update()
        if self.sequence.finished:
            self.show_log("両手を閉じ、安定姿勢への移動が完了しました")
            self.success = True
            self.finished = True
        elif self.sequence.failed:
            self.show_log("姿勢変更シーケンスに失敗しました", "error")
            self.finished = True


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MoveStableNode()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().warning("Ctrl+Cで中断しました")
    finally:
        if node is not None:
            if node.arm.is_moving:
                node.arm.cancel_goal()
            for side in ("right", "left"):
                if node.hand.is_moving[side]:
                    node.hand.cancel_goal(side)
            # 非同期キャンセル要求を処理
            deadline = time.monotonic() + 2.0
            while rclpy.ok() and time.monotonic() < deadline:
                if (not node.arm.is_moving and not any(node.hand.is_moving.values())):
                    break
                rclpy.spin_once(node, timeout_sec=0.1)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
