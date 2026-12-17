"""Start everything: Gazebo, SLAM, Nav2, MoveIt 2 and our nodes.

ros2 launch turtlebot3_voice_manipulation simulation.launch.py
    gui:=false      no Gazebo window
    voice:=true     use the microphone
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ME = 'turtlebot3_voice_manipulation'


def include(package, file, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def node(name, **options):
    return Node(package=ME, executable=name, output='screen',
                parameters=[{'use_sim_time': True}], **options)


def generate_launch_description():
    world = os.path.join(get_package_share_directory(ME), 'worlds', 'voice_pick.world')
    gui = LaunchConfiguration('gui')
    # Gazebo's launch file leaves an empty "params_file" behind, so name Nav2's own file.
    nav2_params = os.path.join(get_package_share_directory('nav2_bringup'), 'params', 'nav2_params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('voice', default_value='false'),

        # Robot: official TurtleBot3 Waffle Pi with the OpenMANIPULATOR-X arm
        include('gazebo_ros', 'gazebo.launch.py', world=world, gui=gui),
        include('turtlebot3_manipulation_gazebo', 'base.launch.py', use_sim='true'),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-topic', 'robot_description', '-entity', 'turtlebot3', '-z', '0.01']),

        # These need the robot to exist first
        TimerAction(period=12.0, actions=[
            include('slam_toolbox', 'online_async_launch.py', use_sim_time='true'),
            include('nav2_bringup', 'navigation_launch.py', use_sim_time='true',
                    params_file=nav2_params),
            include('turtlebot3_manipulation_moveit_config', 'move_group.launch.py', use_sim='true'),
        ]),

        node('command_parser_node'),
        node('object_detection_node', remappings=[('image_raw', '/pi_camera/image_raw'),
                                                  ('camera_info', '/pi_camera/camera_info')]),
        node('navigation_node'),
        node('manipulation_node'),
        node('mission_manager_node'),
        node('whisper_node', condition=IfCondition(LaunchConfiguration('voice'))),
    ])
