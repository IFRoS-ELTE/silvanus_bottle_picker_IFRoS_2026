"""Starts the bottle detector.

    ros2 launch bottle_perception detector.launch.py                 # simulation
    ros2 launch bottle_perception detector.launch.py use_sim_time:=false confidence:=0.4
    ros2 launch bottle_perception detector.launch.py classes:="['bottle', 'lying bottle']"
    ros2 launch bottle_perception detector.launch.py extra_class_confidence:=0.6
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true in Gazebo, false on the real robot'),
        DeclareLaunchArgument('model', default_value='yoloe-11l-seg.pt',
                              description='Weights: yoloe-11l-seg.pt (YOLOE, default) or '
                                          'yolo11n.pt (COCO)'),
        DeclareLaunchArgument('confidence', default_value='0.25',
                              description='Minimum confidence (0-1) to accept a detection'),
        DeclareLaunchArgument('classes',
                              default_value="['bottle', 'horizontal bottle']",
                              description='YOLOE text prompts (several descriptions of a '
                                          'bottle, nothing else: no floor, no table; '
                                          'overlapping boxes are merged)'),
        DeclareLaunchArgument('extra_class_confidence', default_value='0.5',
                              description='Minimum confidence for every class but the first '
                                          '(bottle uses confidence)'),
        DeclareLaunchArgument('image_topic', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument('reliable', default_value='false',
                              description='true over Wi-Fi (real robot): best effort loses big images'),
    ]
    detector = Node(
        package='bottle_perception',
        executable='bottle_detector',
        name='bottle_detector',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'model': LaunchConfiguration('model'),
            'confidence': LaunchConfiguration('confidence'),
            'classes': LaunchConfiguration('classes'),
            'extra_class_confidence': LaunchConfiguration('extra_class_confidence'),
            'image_topic': LaunchConfiguration('image_topic'),
            'reliable': LaunchConfiguration('reliable'),
        }],
    )
    return LaunchDescription(args + [detector])
