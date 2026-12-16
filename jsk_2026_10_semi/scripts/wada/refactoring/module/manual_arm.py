#!/usr/bin/env python3

import threading
import queue
import math
from .config import ArmRobotConfig, RealRobotConfig

class ManualArmController:
    def __init__(self, arm_controller, show_log):
        self.arm = arm_controller
        self.show_log = show_log
        self.active = False
        self.finished = False
        self.selected_joint = 0
        self.step = 0.05
        self.joint_names = ArmRobotConfig.arm_JOINT_NAMES
        self.commands = queue.Queue()

    def start(self):
        if self.active:
            return
        self.active = True
        self.finished = False
        self.commands = queue.Queue()

        if RealRobotConfig.manual_arm_mode:
            self.show_log("手動操作を開始します")
            self.show_help()
            self.thread = threading.Thread(target=self.input_loop,daemon=True)
            self.thread.start()
        else:
            self.show_log("自動補正モードを開始します")

    def show_help(self):
        for i, name in enumerate(self.joint_names):
            print(f"{i:2d}: {name}")
        print("+       : 角度を増加")
        print("-       : 角度を減少")
        print("show    : 現在の関節角度")
        print("save    : 現在の姿勢を出力")
        print("next    : 手動調整の終了")
        print("cancel  : 腕の動作キャンセル")

    def input_loop(self):
        while self.active:
            try:
                command = input("MANUAL > ").strip()
            except EOFError:
                return
            self.send_command(command)
            if command == "next":
                return

    def update(self):
        if not self.active:
            return
        try:
            command = self.commands.get_nowait()
        except queue.Empty:
            return
        # プログラムからの関節角度指令
        if isinstance(command, dict):
            if self.arm.is_moving:
                self.commands.put(command)
                return
            self.arm.upper_body_callback(command)
            return
        if command.isdigit():
            index = int(command)
            if 0 <= index < len(self.joint_names):
                self.selected_joint = index
                name = self.joint_names[index]
                print(f"Selected: {name}")
                print(self.arm.current_joints.get(name))
        elif command == "+":
            self.move_relative(self.step)
        elif command == "-":
            self.move_relative(-self.step)
        elif command == "show":
            self.show_current_joints()
        elif command == "save":
            self.save_pose()
        elif command == "cancel":
            self.arm.cancel_goal()
        elif command == "next":
            if self.arm.is_moving:
                self.show_log("腕の動作が終わるまで待ちます")
                # 動作完了後に再度処理する
                self.send_command("next")
                return
            self.active = False
            self.finished = True
            self.show_log("手動調整を終了します")
        elif command == "help":
            self.show_help()

    def move_relative(self, delta):
        if self.arm.is_moving:
            self.show_log("腕は動作中です")
            return
        name = self.joint_names[self.selected_joint]
        current = self.arm.current_joints.get(name)
        if current is None or not math.isfinite(current):
            self.show_log("有効な関節角度が未取得です")
            return
        target = {name: current + delta}
        self.arm.upper_body_callback(target)

    def show_current_joints(self):
        for i, name in enumerate(self.joint_names):
            current = self.arm.current_joints.get(name)
            if current is not None:
                print(f"{i:2d}: {name}: {current:.4f}")

    def save_pose(self):
        if self.arm.is_moving:
            return
        current = self.arm.current_joints.copy()
        if not all(name in current for name in self.joint_names):
            print("関節角度が未取得です")
            return
        print("ArmRobotConfig.alltarget.append({")
        for name in self.joint_names:
            print(f'    "{name}": {current[name]:.4f},')
        print("})")

    def send_command(self, command):
        if not self.active:
            return False
        self.commands.put(command)
        return True

    def send_target(self, target):
        if not self.active:
            return False
        if RealRobotConfig.manual_arm_mode:
            return False
        if not isinstance(target, dict):
            return False
        if not all(name in self.joint_names and isinstance(value, (int, float)) and math.isfinite(value) for name, value in target.items()):
            return False
        self.commands.put(target.copy())
        return True

    #自動補正を終了する関数
    def finish_adjustment(self):
        if not self.active:
            return False
        if RealRobotConfig.manual_arm_mode:
            return False
        self.commands.put("next")
        return True