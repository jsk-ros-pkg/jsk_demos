"""ros2 launch g1_chat chat.launch.py [env_file:=/path/.env] [stt:=true google_cloud_credentials_json:=...]

stt:=true also starts ros_speech_recognition on /microphone/audio.
animation_server:=true also starts g1_animation's animation_server (controller:=... for the real robot).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    stt_launch = PathJoinSubstitution(
        [FindPackageShare('ros_speech_recognition'), 'launch', 'speech_recognition.launch.xml'])
    return LaunchDescription([
        DeclareLaunchArgument('env_file', default_value='.env'),
        DeclareLaunchArgument('gather_file', default_value='',
                              description='yaml of items to find out (config/gather.yaml)'),
        DeclareLaunchArgument('nudge_sec', default_value='-1.0',
                              description='silence before the robot speaks again (<0: use yaml)'),
        DeclareLaunchArgument('speech_mode', default_value='action',
                              description='action: /robotsound_jp SoundRequest action, topic: /robotsound_jp/text'),
        DeclareLaunchArgument('speaker', default_value='', description='voicevox speaker (id or name)'),
        DeclareLaunchArgument('model', default_value='gemini-3.5-flash-lite'),
        DeclareLaunchArgument('stt', default_value='false'),
        DeclareLaunchArgument('animation_server', default_value='false',
                              description='also start g1_animation animation_server'),
        DeclareLaunchArgument('controller', default_value='upper_body_controller',
                              description='trajectory controller used by animation_server'),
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
        Node(package='g1_animation', executable='animation_server', name='g1_animation',
             output='screen', condition=IfCondition(LaunchConfiguration('animation_server')),
             parameters=[{'controller': LaunchConfiguration('controller')}]),
        Node(package='g1_chat', executable='chat_node', name='chat', output='screen',
             parameters=[{'env_file': LaunchConfiguration('env_file'),
                          'model': LaunchConfiguration('model'),
                          'gather_file': LaunchConfiguration('gather_file'),
                          'speech_mode': LaunchConfiguration('speech_mode'),
                          'speaker': LaunchConfiguration('speaker'),
                          'nudge_sec': ParameterValue(LaunchConfiguration('nudge_sec'),
                                                      value_type=float)}]),
    ])
