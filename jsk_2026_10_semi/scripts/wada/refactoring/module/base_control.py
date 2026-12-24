#!/usr/bin/env python3
from .config import BaseRobotConfig
from geometry_msgs.msg import Twist

class BaseController:
    def __init__(self, show_log, node):
        self.show_log = show_log
        self.show_log("足回り関連の初期化を行います")
        self.geometry_publisher = node.create_publisher(Twist,'/cmd_vel',10)

    def move(self,lx,ly,lz,rx,ry,rz):
        self.show_log("指定速度で運動させます")
        ge_msg = Twist()
        if abs(lx)>BaseRobotConfig.walk_speed_max or abs(ly)>BaseRobotConfig.walk_speed_max or abs(lz)>BaseRobotConfig.walk_speed_max:
            self.show_log("並進入力速度が大きすぎます","error")
            return
        if abs(rx)>BaseRobotConfig.rotate_speed_max or abs(ry)>BaseRobotConfig.rotate_speed_max or abs(rz)>BaseRobotConfig.rotate_speed_max:
            self.show_log("回転入力速度が大きすぎます","error")
            return
        ge_msg = Twist()
        ge_msg.linear.x = lx
        ge_msg.linear.y = ly
        ge_msg.linear.z = lz
        ge_msg.angular.x = rx
        ge_msg.angular.y = ry
        ge_msg.angular.z = rz
        self.geometry_publisher.publish(ge_msg)
        self.show_log(f"Base出力: {ge_msg}")

    def stop(self):
        self.geometry_publisher.publish(Twist())
        self.show_log("Baseに停止指令を送信しました")