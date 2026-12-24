# g1_animation

Expressive upper-body animations (waist + both arms) of the G1 as an action server.
The G1 has no face or neck, so every emotion is body language.

    cd colcon_ws && colcon build --symlink-install --packages-select g1_animation_interfaces g1_animation
    source install/setup.bash
    ros2 run g1_animation animation_server            # or: ros2 launch g1_animation animation.launch.py
    ros2 run g1_animation animation_server --ros-args -p controller:=gear_sonic_controller   # real robot

    ros2 run g1_animation animate --list
    ros2 run g1_animation animate happy [--speed 1.5] [--duration 6]
    ros2 run g1_animation animate all                 # every animation in turn

Action `/g1_animation/animate` (`g1_animation_interfaces/action/Animate`: `name`, `speed`, `duration`).
A new goal preempts the running one; cancel stops the arms in place. Every animation starts from the
current pose (first move limited to 1.5 rad/s) and ends in the neutral pose.

| name | what it does | loops (default s) |
|---|---|---|
| butler | right hand on chest, left behind, deep bow | no |
| talking | forearms raised, alternating small gestures | 6 |
| laughing | hands on belly, body shaking | 3.5 |
| happy | arms up in a V, swaying | 3 |
| smile | slight tilt, arms softly open, palms up | no |
| grin | leaning in, hands rubbing together | 2.5 |
| crying | hands at the face, sobbing | 5 |
| surprised | jerks back, hands up | no |
| angry | hands on hips, sharp head shakes | 3.5 |

Add or tune animations in `g1_animation/animations.py` (keyframes, joint conventions in its docstring).
Do not run it together with a node that also drives `upper_body_controller` (e.g. demo.py): the last goal wins.

## Testing with MoveIt + RViz (mock hardware)

    cd semi2_ws/src/jsk-ros-pkg/g1_ros && ros2 launch g1_moveit_config demo.launch.py hand_type:=inspire_dfq
    ros2 run g1_animation animation_server
    ros2 run g1_animation animate all

Unit tests (no ROS needed): `PYTHONPATH=src/g1_animation python3 -m pytest src/g1_animation/test`.
