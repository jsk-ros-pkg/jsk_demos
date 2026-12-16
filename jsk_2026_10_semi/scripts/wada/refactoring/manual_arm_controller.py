
#!/usr/bin/env python3

import rclpy
import math
import time
import threading
import queue

from rclpy.node import Node

from module.arm_control import ArmController
from module.config import ArmRobotConfig


class ManualArmNode(Node):

    def __init__(self):
        super().__init__("manual_arm_node")
        self.arm = ArmController(self.show_log, self)
        self.joint_names = ArmRobotConfig.arm_JOINT_NAMES
        self.selected_joint = 0
        self.step = 0.2
        # 1回の個別関節操作における最大変化量
        self.max_step = 0.4
        self.running = True
        self.commands = queue.Queue()
        self.show_help()
        # キーボード入力専用スレッド
        self.input_thread = threading.Thread(
            target=self.input_loop,
            daemon=True
        )
        self.input_thread.start()
        # コマンドをROS側で処理する
        self.timer = self.create_timer(0.05,self.command_callback)

    def show_log(self, message, level="info"):
        logger = self.get_logger()
        if level in ("warn", "warning"):
            logger.warning(message)
        elif level == "error":
            logger.error(message)
        else:
            logger.info(message)

    def show_help(self):
        print("\n========== G1 ARM MANUAL CONTROL ==========\n")
        for i, name in enumerate(self.joint_names):
            print(f"{i:2d} : {name}")
        print("\nCommands:")
        print("  number       : select joint")
        print("  +            : increase angle")
        print("  -            : decrease angle")
        print("  step 0.2    : change step size")
        print("  set 0.5      : set absolute angle")
        print("  show         : show current joints")
        print("  save         : print current pose")
        print("  pose 0       : execute preset pose")
        print("  cancel       : cancel motion")
        print("  help         : show help")
        print("  q            : quit")
        print("===========================================\n")

    def input_loop(self):
        while self.running:
            try:
                command = input("Command > ").strip()
                self.commands.put(command)
                if command == "q":
                    break
            except (EOFError, KeyboardInterrupt):
                self.commands.put("q")
                break

    def command_callback(self):
        try:
            command = self.commands.get_nowait()
        except queue.Empty:
            return
        try:
            self.execute_command(command)
        except (ValueError, IndexError) as e:
            self.show_log(f"Invalid command: {e}", "warn")

    def execute_command(self, command):
        args = command.split()
        if not args:
            return

        # 操作関節の選択
        if command.isdigit():
            index = int(command)
            if not 0 <= index < len(self.joint_names):
                print("Invalid joint index")
                return
            self.selected_joint = index
            name = self.joint_names[index]
            current = self.arm.current_joints.get(name)
            print(f"Selected: {name}")
            if current is not None:
                print(f"Current angle: {current:.4f} rad")
        # 相対角度操作
        elif command == "+":
            self.move_relative(self.step)
        elif command == "-":
            self.move_relative(-self.step)
        # 絶対角度操作
        elif args[0] == "set" and len(args) == 2:
            self.move_absolute(float(args[1]))
        # 操作幅変更
        elif args[0] == "step" and len(args) == 2:
            step = float(args[1])
            if not math.isfinite(step) or not 0 < step <= self.max_step:
                print(f"Step must be between 0 and {self.max_step}")
                return
            self.step = step
            print(
                f"Step: {self.step:.4f} rad "
                f"({math.degrees(self.step):.2f} deg)"
            )
        # 現在の関節角度表示
        elif command == "show":
            self.show_current_joints()
        # 現在の姿勢を出力
        elif command == "save":
            self.save_pose()
        # 既存姿勢の再現
        elif args[0] == "pose" and len(args) == 2:
            self.execute_pose(int(args[1]))
        # キャンセル
        elif command == "cancel":
            self.arm.cancel_goal()
        elif command == "help":
            self.show_help()
        elif command == "q":
            self.arm.cancel_goal()
            self.running = False
        else:
            print("Unknown command")

    def move_relative(self, delta):
        name = self.joint_names[self.selected_joint]
        if name not in self.arm.current_joints:
            print("Joint angle is not available")
            return
        current = self.arm.current_joints[name]
        target = current + delta
        self.move_absolute(target)
    def move_absolute(self, position):
        name = self.joint_names[self.selected_joint]
        if self.arm.is_moving:
            print("Arm is currently moving")
            return
        if name not in self.arm.current_joints:
            print("Joint angle is not available")
            return
        if not math.isfinite(position):
            print("Invalid position")
            return
        current = self.arm.current_joints[name]
        if abs(position - current) > self.max_step:
            print("Requested angle change is too large")
            return
        print(
            f"{name}: "
            f"{current:.4f} -> {position:.4f} rad"
        )
        target = {
            name: position
        }
        self.arm.upper_body_callback(target)

    def show_current_joints(self):
        print("\n========== CURRENT JOINTS ==========")
        for i, name in enumerate(self.joint_names):
            position = self.arm.current_joints.get(name)
            marker = "*" if i == self.selected_joint else " "
            if position is None:
                print(f"{marker} {i:2d} {name}: unavailable")
                continue
            print(
                f"{marker} {i:2d} {name:35s}: "
                f"{position:8.4f} rad "
                f"({math.degrees(position):7.2f} deg)"
            )
        print("====================================\n")
    def save_pose(self):
        if self.arm.is_moving:
            print("Wait until the arm has stopped")
            return
        current = self.arm.current_joints.copy()
        if not all(name in current for name in self.joint_names):
            print("Joint states are not fully available")
            return
        print("\nArmRobotConfig.alltarget.append({")
        for name in self.joint_names:
            print(f'    "{name}": {current[name]:.4f},')
        print("})\n")

    def execute_pose(self, index):
        if not 0 <= index < len(ArmRobotConfig.alltarget):
            print("Invalid pose index")
            return
        if self.arm.is_moving:
            print("Arm is currently moving")
            return
        target = ArmRobotConfig.alltarget[index]
        print(f"Executing pose {index}")
        self.arm.upper_body_callback(target)

def main(args=None):
    rclpy.init(args=args)
    node = ManualArmNode()
    try:
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.arm.cancel_goal()
            deadline = time.monotonic() + 3.0
            while (node.arm.is_moving and time.monotonic() < deadline and rclpy.ok()):
                rclpy.spin_once(node, timeout_sec=0.1)
            if node.arm.is_moving:
                node.show_log("Arm stop could not be confirmed","warn")
        node.running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
