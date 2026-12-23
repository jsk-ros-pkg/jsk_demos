"""ros2 launch g1_animation animation.launch.py [controller:=gear_sonic_controller]"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='upper_body_controller'),
        Node(package='g1_animation', executable='animation_server', name='g1_animation',
             output='screen', parameters=[{'controller': LaunchConfiguration('controller')}]),
    ])
