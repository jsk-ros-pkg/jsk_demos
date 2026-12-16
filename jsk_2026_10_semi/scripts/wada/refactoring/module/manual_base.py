
#!/usr/bin/env python3

import time
import math
import threading
import queue

from .config import BaseRobotConfig, RealRobotConfig


class ManualBaseController:
    def __init__(self, base_controller, show_log):
        self.base = base_controller
        self.show_log = show_log
        self.active = False
        self.finished = False
        self.is_moving = False
        self.commands = queue.Queue()
        self.stop_requested = threading.Event()
        self.speed = BaseRobotConfig.manual_walk_speed
        self.rotate_speed = BaseRobotConfig.manual_rotate_speed
        self.duration = BaseRobotConfig.manual_move_duration
        self.move_until = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.rz = 0.0

    def start(self):
        if self.active:
            return
        self.active = True
        self.finished = False
        self.is_moving = False
        self.manual_mode = RealRobotConfig.manual_base_mode
        self.commands = queue.Queue()
        self.stop_requested.clear()
        self.base.stop()
        if self.manual_mode:
            self.show_log("Base手動操作を開始します", "info")
            self.show_help()
            self.thread = threading.Thread(target=self.input_loop, daemon=True)
            self.thread.start()
        else:
            self.show_log("Base自動補正を開始します", "info")

    def show_help(self):
        print("\n========== BASE CONTROL ==========")
        print("w        : forward")
        print("s        : backward")
        print("a        : left")
        print("d        : right")
        print("q        : rotate left")
        print("e        : rotate right")
        print("speed 0.2    : linear speed")
        print("rotate 0.2   : angular speed")
        print("duration 0.5 : move duration")
        print("stop     : stop")
        print("next     : finish")
        print("help     : show commands")
        print("==================================\n")

    def input_loop(self):
        while self.active:
            try:
                command = input("BASE > ").strip()
            except EOFError:
                self.stop_requested.set()
                return
            if not self.active:
                return
            if command == "stop":
                self.stop_requested.set()
            else:
                self.commands.put(command)
            if command == "next":
                return

    def update(self):
        if not self.active:
            return
        now = time.monotonic()
        # 停止指令を優先
        if self.stop_requested.is_set():
            self.stop()
            self.stop_requested.clear()
            while True:
                try:
                    self.commands.get_nowait()
                except queue.Empty:
                    break
            return
        # 移動中は速度指令を繰り返し送信
        if self.is_moving:
            if now >= self.move_until:
                self.stop()
                self.show_log("Baseの移動が終了しました", "info")
            else:
                self.base.move(self.vx, self.vy, 0.0, 0.0, 0.0, self.rz)
                return
        # コマンド取得
        try:
            command = self.commands.get_nowait()
        except queue.Empty:
            return
        # プログラムからの速度指令
        if isinstance(command, tuple):
            self.start_move(*command)
            return
        args = command.split()
        if not args:
            return
        if command == "w":
            self.start_move(self.speed, 0.0, 0.0)
        elif command == "s":
            self.start_move(-self.speed, 0.0, 0.0)
        elif command == "a":
            self.start_move(0.0, self.speed, 0.0)
        elif command == "d":
            self.start_move(0.0, -self.speed, 0.0)
        elif command == "q":
            self.start_move(0.0, 0.0, self.rotate_speed)
        elif command == "e":
            self.start_move(0.0, 0.0, -self.rotate_speed)
        elif args[0] == "speed" and len(args) == 2:
            self.change_speed(args[1])
        elif args[0] == "rotate" and len(args) == 2:
            self.change_rotate_speed(args[1])
        elif args[0] == "duration" and len(args) == 2:
            self.change_duration(args[1])
        elif command == "next":
            self.stop()
            self.active = False
            self.finished = True
            self.show_log("Base手動操作を終了します", "info")
        elif command == "help":
            self.show_help()
        else:
            print("Unknown command")

    def start_move(self, vx, vy, rz, duration=None):
        if duration is None:
            duration = self.duration
        if not all(math.isfinite(v) for v in (vx, vy, rz, duration)):
            return False
        # 手動調整用の速度・時間制限
        if math.hypot(vx, vy) > 0.3:
            return False
        if abs(rz) > 0.3:
            return False
        if not 0.0 < duration <= 1.0:
            return False
        if not RealRobotConfig.move_base:
            self.show_log("Base操作が無効です", "warn")
            return False
        self.vx = vx
        self.vy = vy
        self.rz = rz
        self.move_until = time.monotonic() + duration
        self.is_moving = True
        self.base.move(vx, vy, 0.0, 0.0, 0.0, rz)
        self.show_log(
            f"Base移動: vx={vx}, vy={vy}, rz={rz}, "
            f"duration={duration}",
            "info")
        return True
    def stop(self):
        self.base.stop()
        self.is_moving = False
        self.vx = 0.0
        self.vy = 0.0
        self.rz = 0.0

    def change_speed(self, value):
        try:
            speed = float(value)
        except ValueError:
            return
        if 0.0 < speed <= 0.3:
            self.speed = speed
            print(f"speed = {self.speed}")

    def change_rotate_speed(self, value):
        try:
            speed = float(value)
        except ValueError:
            return
        if 0.0 < speed <= 0.3:
            self.rotate_speed = speed
            print(f"rotate_speed = {self.rotate_speed}")
    def change_duration(self, value):
        try:
            duration = float(value)
        except ValueError:
            return
        if 0.0 < duration <= 1.0:
            self.duration = duration
            print(f"duration = {self.duration}")

    # プログラムから速度指令を送る
    def send_target(self, vx, vy, rz, duration=None):
        if not self.active or self.manual_mode:
            return False
        self.commands.put((vx, vy, rz, duration))
        return True

    # プログラムから補正終了を通知する
    def finish_adjustment(self):
        if not self.active or self.manual_mode:
            return False
        self.commands.put("next")
        return True

    def request_stop(self):
        self.stop_requested.set()
