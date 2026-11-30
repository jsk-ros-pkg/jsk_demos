# oe_skin_demos

Demos using OE-skin.

## Installation

- [Install ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- Download updated [ros-jazzy-ros1-bridge_0.10.3-0noble_amd64.deb](https://drive.google.com/file/d/1jXZlvovTGa_PU6stJOznvv5ZYkarB62n/view?usp=sharing) and install it by `sudo dpkg -i ros-jazzy-ros1-bridge_0.10.3-0noble_amd64.deb`
  - cf. https://github.com/ros-o/ros1_bridge/pull/2
- [Install ROS One](https://ros.packages.techfak.net/)
- Place this package at `src/oe_skin_demos` in your workspace (e.g., `~/catkin_ws`).
- Install this package:
  ```bash
  source /opt/ros/one/setup.bash  # Please see https://ros.packages.techfak.net/ for how to install ROS One
  sudo apt install ros-one-jsk-tools
  sudo apt install python3-vcstool
  vcs import src < src/oe_skin_demos/one.repos
  rosdep install --from-paths src --ignore-src -r -y
  catkin build oe_skin_demos
  source devel/setup.bash
  ```

## Execution

- Setup NEXTAGE
- Launch Amazing Hand and sensor data processing:
  - `source /opt/ros/one/setup.bash`
  - `rossetmaster` to NEXTAGE
  - `rossetip`
  - `roslaunch oe_skin_demos oe_skin_nextage.launch launch_right:=true launch_left:=false right_middle_pos:='[35, -10, 30, -33, 30, -30, 30, -20]'`
    - `right_middle_pos` should be `middle_pos` of your Amazing Hand
- Run `ros1_bridge` to get sensor data:
  - `source /opt/ros/one/setup.bash`
  - `rossetmaster` to NEXTAGE
  - `rossetip`
  - `source /opt/ros/jazzy/setup.bash`
  - `export ROS_DOMAIN_ID=10`
  - `ros2 run ros1_bridge dynamic_bridge --bridge-all-topics`
- Execute robot motion:
  - `source /opt/ros/one/setup.bash`
  - `rossetmaster` to NEXTAGE
  - `rossetip`
  - ``roseus `rospack find oe_skin_demos`/euslisp/demo.l``
    - Follow the instructions displayed
