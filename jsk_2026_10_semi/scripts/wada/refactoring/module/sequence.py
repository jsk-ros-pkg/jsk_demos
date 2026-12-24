#!/usr/bin/env python3

import time
from .config import RobotStatus,ArmRobotConfig,StepType,SequenceStep
from enum import Enum, auto
from .manual_arm import ManualArmController
from .manual_base import ManualBaseController

class SequenceManager:
    def __init__(self, arm_controller, hand_controller,base_controller,show_log,start_find_gift=None,update_find_gift=None):
        show_log("StatusManagerを初期化します")
        self.show_log = show_log
        self.arm = arm_controller
        self.manual_arm = ManualArmController(self.arm,self.show_log)
        self.hand = hand_controller
        self.base = base_controller
        self.manual_base = ManualBaseController(self.base, self.show_log)
        self.steps =[]
        self.start_find_gift = start_find_gift
        self.update_find_gift = update_find_gift

        show_log("StatusManagerの初期化が終了しました")
        self.index = 0
        self.started = False
        self.finished = False
        self.failed = False
        self.wait_until = 0.0
        
    def reset(self):
        self.index = 0
        self.started = False
        self.finished = False
        self.failed = False
        self.wait_until = 0.0

    def set_sequence(self, steps):
        if self.started:
            raise RuntimeError("実行中のシーケンスは変更できません")
        self.steps = list(steps)
        self.reset()

    def update(self):
        if self.finished or self.failed:
            return

        if self.index >= len(self.steps):
            self.finished = True
            self.show_log("腕系の運動はすべて終了しています")
            return

        step = self.steps[self.index]
        step_type = step[0]

        self.show_log(f"腕系のStatus:{step_type}")

        if step_type == StepType.WAIT:
            if not self.started:
                self.wait_until = time.monotonic() + step[1]
                self.started = True
            if time.monotonic() > self.wait_until:
                self.next_step()
            return

        if step_type == StepType.ARM:
            if not self.started:
                arg = step[1]
                if isinstance(arg, int):
                    target = ArmRobotConfig.alltarget[arg].copy()
                elif isinstance(arg, dict):
                    target = arg.copy()
                else:
                    self.fail(f"不正なアーム指令: {arg}")
                    return
                sent = self.arm.upper_body_callback(target)
                if sent:
                    self.started = True
                return
            if not self.arm.is_moving:
                if self.arm.last_success is True:
                    self.next_step()
                elif self.arm.last_success is False:
                    self.fail("アームの動きに失敗しました")
            return

        if step_type == StepType.HAND:
            side, action = step[1], step[2]

            if not self.started:
                sent = self.hand.timer_callback(side,action)
                if sent:
                    self.started = True
                return
            if not self.hand.is_moving[side]:
                if self.hand.last_success[side] is True:
                    self.next_step()
                elif self.hand.last_success[side] is False:
                    self.fail("ハンドの動きに失敗しました")

        if step_type == StepType.BASE:
            velocity = step[1]
            duration = step[2]
            if not self.started:
                self.wait_until = time.monotonic() + duration
                self.started = True
                self.show_log("Baseの移動を開始します", "info")
            if time.monotonic() >= self.wait_until:
                self.base.stop()
                self.next_step()
                return
            # 動作中は速度指令を繰り返し送信
            self.base.move(velocity, 0.0, 0.0, 0.0, 0.0, 0.0)
            return
        elif step_type == StepType.MANUAL:
            if not self.started:
                self.manual_arm.start()
                self.started = True
            self.manual_arm.update()
            if self.manual_arm.finished:
                self.manual_arm.finished = False
                # 次のStepへ進む
                self.next_step()
            return
        elif step_type == StepType.MANUAL_BASE:
            if not self.started:
                self.manual_base.start()
                self.started = True
            self.manual_base.update()
            if self.manual_base.finished:
                self.manual_base.finished = False
                self.next_step()
            return
        elif step_type == StepType.FIND_GIFT:
            if not self.started:
                self.start_find_gift()
                self.started = True

            result = self.update_find_gift()

            if result == "FINISHED":
                self.next_step()
            elif result == "FAILED":
                self.fail("Giftへの自動接近に失敗しました")

            return

    def next_step(self):
        self.index += 1
        self.started = False

    def fail(self, reason):
        self.failed = True
        self.manual_base.active = False
        self.manual_base.stop()
        if self.arm.is_moving:
            self.arm.cancel_goal()
        self.manual_arm.active = False
        self.show_log(reason, "error")
