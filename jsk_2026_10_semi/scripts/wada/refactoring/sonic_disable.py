#!/usr/bin/env python3
"""Dedicated foreground terminal for a manual SONIC disable request (Linux)."""
import argparse
import os
import select
import sys
import termios
import time
import tty

SERVICE = '/gear_sonic_interface/enable_control'


class Switch:
    def __init__(self, client, request):
        self.client = client
        self.request = request
        self.future = None
        self.deadline = 0.
        self.ready = None

    def tick(self, key, now):
        connected = self.client.service_is_ready()
        if connected != self.ready:
            print('サービス検出。X で false を送信' if connected else '未接続。要求は保留しません', flush=True)
            self.ready = connected
        if self.future is not None:
            if self.future.done():
                try:
                    response = self.future.result()
                    print('応答 success=%s %s（機体の状態は未確認）' %
                          (response.success, response.message), flush=True)
                except Exception as exc:
                    print('応答エラー。結果不明', exc, flush=True)
                self.future = None
            elif now >= self.deadline:
                self.client.remove_pending_request(self.future)
                self.future = None
                print('応答なし。実行の有無は不明。自動再送なし', flush=True)
        if key.lower() != b'x':
            return
        if not connected or self.future is not None:
            print('未接続または応答待ちのため新規送信なし', flush=True)
            return
        try:
            self.future = self.client.call_async(self.request)
            self.deadline = now + 1.
            print('false 送信。応答待ち', flush=True)
        except Exception as exc:
            print('呼び出し失敗', exc, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', action='store_true', help='実機サービスを使用')
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error('専用の対話端末で起動してください')
    if not args.live:
        print('キー練習モード。ROS通信なし。実機接続には --live を指定')
        switch = None
    else:
        import rclpy
        from std_srvs.srv import SetBool
        rclpy.init(args=[])
        node = rclpy.create_node('sonic_disable_terminal', use_global_arguments=False)
        client = node.create_client(SetBool, SERVICE)
        switch = Switch(client, SetBool.Request(data=False))
        print('実機用', SERVICE, 'ROS_DOMAIN_ID=', os.getenv('ROS_DOMAIN_ID','0'))
    print('この端末だけで有効。X = 制御解除要求（転倒のおそれ） / Q = 送信せず終了')
    fd = sys.stdin.fileno()
    original = termios.tcgetattr(fd)
    released = 0.
    try:
        tty.setcbreak(fd)
        while switch is None or rclpy.ok():
            if switch is not None:
                rclpy.spin_once(node, timeout_sec=0.)
            key = b''
            if select.select([fd], [], [], .02)[0]:
                keys = os.read(fd, 1024).lower()
                if not keys or b'q' in keys:
                    break
                if b'x' in keys:
                    now = time.monotonic()
                    if now >= released:
                        key = b'x'
                    released = now + 1.
            if switch is not None:
                switch.tick(key, time.monotonic())
            elif key:
                print('練習 X を検出。送信なし', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, original)
        if switch is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
