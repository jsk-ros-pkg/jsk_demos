#!/usr/bin/env python3
"""Expressive upper-body animations of the G1 as an action server.

  action  /g1_animation/animate   g1_animation_interfaces/action/Animate
  sub     /joint_states
  client  /<controller>/follow_joint_trajectory   (default upper_body_controller)

Each animation (animations.py) is sampled into one dense joint trajectory and
sent to the controller, which then ends in the neutral pose. A new goal
preempts the running animation; cancelling stops the arms where they are.

  ros2 run g1_animation animation_server
  # real robot
  ros2 run g1_animation animation_server --ros-args -p controller:=gear_sonic_controller

  ros2 run g1_animation animate --list
  ros2 run g1_animation animate happy
  ros2 run g1_animation animate all          # every animation in turn
"""

import sys
import threading
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from g1_animation_interfaces.action import Animate
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from .animations import ANIMATIONS, JOINT_NAMES, NAMES, keyframes, sample


class AnimationServer(Node):
    def __init__(self):
        super().__init__("g1_animation")
        controller = self.declare_parameter("controller", "upper_body_controller").value
        self.rate = self.declare_parameter("rate", 20.0).value  # trajectory sampling [Hz]
        cb = ReentrantCallbackGroup()
        self.client = ActionClient(
            self, FollowJointTrajectory, f"/{controller}/follow_joint_trajectory",
            callback_group=cb)
        self.latest = {}  # /joint_states has several publishers, so merge them
        self.create_subscription(JointState, "/joint_states", self.on_joint_states, 10,
                                 callback_group=cb)
        self.current = None  # (goal handle, trajectory goal handle) of the running animation
        self.lock = threading.Lock()
        self.server = ActionServer(
            self, Animate, "~/animate", self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb)
        self.get_logger().info(f"ready (controller {controller}): {', '.join(NAMES)}")

    def on_joint_states(self, msg):
        self.latest.update(zip(msg.name, msg.position))

    def on_goal(self, req):
        if req.name not in ANIMATIONS:
            self.get_logger().warn(f"unknown animation {req.name!r}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, goal_handle):
        req = goal_handle.request
        result = Animate.Result()
        with self.lock:  # preempt the running one: its loop sees it is no longer current
            self.current = goal_handle
        missing = [n for n in JOINT_NAMES if n not in self.latest]
        if missing or not self.client.wait_for_server(timeout_sec=2.0):
            goal_handle.abort()
            result.message = (f"no /joint_states for {missing[:2]}..." if missing
                              else "controller action server not available")
            return result

        frames = keyframes(req.name, {n: self.latest[n] for n in JOINT_NAMES},
                           req.speed, req.duration)
        total = frames[-1][0]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        for t, pose in sample(frames, self.rate):
            p = JointTrajectoryPoint()
            p.positions = [pose[n] for n in JOINT_NAMES]
            p.time_from_start = Duration(seconds=t).to_msg()
            goal.trajectory.points.append(p)
        self.get_logger().info(f"{req.name}: {total:.1f} s")

        send = self.client.send_goal_async(goal)
        while not send.done():
            time.sleep(0.01)
        traj = send.result()
        if not traj.accepted:
            goal_handle.abort()
            result.message = "controller rejected the trajectory"
            return result

        start = time.monotonic()
        done = traj.get_result_async()
        fb = Animate.Feedback()
        fb.name = req.name
        while not done.done():
            with self.lock:
                preempted = self.current is not goal_handle
            if preempted:  # the new goal's trajectory has replaced ours in the controller
                goal_handle.abort()
                result.message = "preempted"
                return result
            if goal_handle.is_cancel_requested:
                traj.cancel_goal_async()
                goal_handle.canceled()
                result.message = "canceled"
                return result
            if time.monotonic() - start > total + 5.0:
                traj.cancel_goal_async()
                goal_handle.abort()
                result.message = "timeout"
                return result
            fb.progress = min(1.0, (time.monotonic() - start) / total)
            goal_handle.publish_feedback(fb)
            time.sleep(0.1)

        with self.lock:
            preempted = self.current is not goal_handle
        if preempted:  # the controller ended our trajectory because a new one replaced it
            goal_handle.abort()
            result.message = "preempted"
            return result
        code = done.result().result.error_code
        ok = code == FollowJointTrajectory.Result.SUCCESSFUL
        (goal_handle.succeed if ok else goal_handle.abort)()
        result.success = ok
        result.message = "done" if ok else f"controller error_code {code}"
        return result


def main(args=None):
    rclpy.init(args=args)
    node = AnimationServer()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


def cli(args=None):
    """animate NAME|all [--speed X] [--duration X] | animate --list"""
    argv = [a for a in (sys.argv[1:] if args is None else args)]
    if not argv or argv[0] in ("-h", "--help") or "--list" in argv:
        for n, a in ANIMATIONS.items():
            print(f"{n:10s} {a.description}")
        return
    opts = {"--speed": 1.0, "--duration": 0.0}
    for key in opts:
        if key in argv:
            i = argv.index(key)
            opts[key] = float(argv[i + 1])
            del argv[i:i + 2]
    names = NAMES if argv[0] == "all" else argv[:1]
    for n in names:
        if n not in ANIMATIONS:
            sys.exit(f"unknown animation {n!r}; try --list")
    rclpy.init()
    node = rclpy.create_node("animate_cli")
    client = ActionClient(node, Animate, "/g1_animation/animate")
    if not client.wait_for_server(timeout_sec=5.0):
        sys.exit("/g1_animation/animate not available (ros2 run g1_animation animation_server)")
    try:
        for n in names:
            goal = Animate.Goal(name=n, speed=float(opts["--speed"]),
                                duration=float(opts["--duration"]))
            print(f"{n} ...", flush=True)
            send = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, send)
            gh = send.result()
            if not gh.accepted:
                print("  rejected")
                continue
            res = gh.get_result_async()
            rclpy.spin_until_future_complete(node, res)
            r = res.result().result
            print(f"  {'ok' if r.success else 'failed'}: {r.message}")
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
