"""ros2 launch g1_chat chat.launch.py [env_file:=/path/.env] [stt:=true google_cloud_credentials_json:=...]

stt:=true also starts ros_speech_recognition on /microphone/audio.
animation_server:=true also starts g1_animation's animation_server (controller:=... for the real robot).
eye_display:=true also starts eye_display's demo_dual.launch.py (port_right:=, port_left:=, ...);
eyes:=false stops Gemini from setting the eye expression.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import (AnyLaunchDescriptionSource,
                                               PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    stt_launch = PathJoinSubstitution(
        [FindPackageShare('ros_speech_recognition'), 'launch', 'speech_recognition.launch.xml'])
    eye_launch = PathJoinSubstitution(
        [FindPackageShare('eye_display'), 'launch', 'demo_dual.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('env_file', default_value='.env'),
        DeclareLaunchArgument('gather_file', default_value='',
                              description='yaml of items to find out (config/gather.yaml)'),
        DeclareLaunchArgument('nudge_sec', default_value='-1.0',
                              description='silence before the robot speaks again (<0: use yaml)'),
        DeclareLaunchArgument('speech_mode', default_value='action',
                              description='action: /robotsound_jp SoundRequest action, topic: /robotsound_jp/text'),
        DeclareLaunchArgument('speech_source', default_value='speech_to_text',
                              description='speech_to_text (/speech_to_text), final or partial '
                                          '(std_msgs/String on /speech/final|partial from stt.py)'),
        DeclareLaunchArgument('speaker', default_value='', description='voicevox speaker (id or name)'),
        DeclareLaunchArgument('model', default_value='gemini-3.5-flash-lite'),
        DeclareLaunchArgument('stt', default_value='false'),
        DeclareLaunchArgument('animation_server', default_value='false',
                              description='also start g1_animation animation_server'),
        DeclareLaunchArgument('controller', default_value='upper_body_controller',
                              description='trajectory controller used by animation_server'),
        DeclareLaunchArgument('eyes', default_value='true',
                              description='let Gemini set the eye_display expression'),
        DeclareLaunchArgument('eye_display', default_value='false',
                              description='also start eye_display demo_dual.launch.py'),
        DeclareLaunchArgument('port_right', default_value='/dev/right_eye'),
        DeclareLaunchArgument('port_left', default_value='/dev/left_eye'),
        DeclareLaunchArgument('direction_right', default_value='6'),
        DeclareLaunchArgument('direction_left', default_value='6'),
        DeclareLaunchArgument('audio_topic', default_value='/microphone/audio'),
        DeclareLaunchArgument('google_cloud_credentials_json', default_value=''),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(stt_launch),
            launch_arguments={
                'engine': 'GoogleCloudStream', 'language': 'ja-JP',
                'audio_topic': LaunchConfiguration('audio_topic'),
                'launch_sound_play': 'false',
                'google_cloud_credentials_json': LaunchConfiguration('google_cloud_credentials_json'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('stt'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(eye_launch),
            launch_arguments={
                'port_right': LaunchConfiguration('port_right'),
                'port_left': LaunchConfiguration('port_left'),
                'direction_right': LaunchConfiguration('direction_right'),
                'direction_left': LaunchConfiguration('direction_left'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('eye_display'))),
        Node(package='g1_animation', executable='animation_server', name='g1_animation',
             output='screen', condition=IfCondition(LaunchConfiguration('animation_server')),
             parameters=[{'controller': LaunchConfiguration('controller')}]),
        Node(package='g1_chat', executable='chat_node', name='chat', output='screen',
             parameters=[{'env_file': LaunchConfiguration('env_file'),
                          'model': LaunchConfiguration('model'),
                          'gather_file': LaunchConfiguration('gather_file'),
                          'speech_mode': LaunchConfiguration('speech_mode'),
                          'speaker': LaunchConfiguration('speaker'),
                          'speech_source': LaunchConfiguration('speech_source'),
                          'eyes': ParameterValue(LaunchConfiguration('eyes'), value_type=bool),
                          'nudge_sec': ParameterValue(LaunchConfiguration('nudge_sec'),
                                                      value_type=float)}]),
    ])
