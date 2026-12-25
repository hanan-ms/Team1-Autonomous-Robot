"""Start the Task 2 sensing pipeline; motion is opt-in."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description = get_package_share_directory('autonomous_final_description')
    return LaunchDescription([
        DeclareLaunchArgument('spawn_y', default_value='-0.2'),
        DeclareLaunchArgument('view_camera', default_value='true'),
        DeclareLaunchArgument('start_controller', default_value='false'),
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE',
            os.path.join(description, 'config', 'fastdds_large_data.xml'),
        ),
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(description, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={
                'world': os.path.join(description, 'worlds', 'task2_obstacle_avoidance.sdf'),
                'spawn_y': LaunchConfiguration('spawn_y'),
                'view_camera': 'false',
            }.items(),
        )]),
        Node(package='autonomous_perception', executable='ultrasonic_adapter',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='autonomous_perception', executable='obstacle_detector',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='autonomous_perception', executable='lane_detector',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='rqt_image_view', executable='rqt_image_view',
             arguments=['/perception/lane_debug'],
             condition=IfCondition(LaunchConfiguration('view_camera'))),
        Node(package='autonomous_navigation', executable='motion_controller',
             parameters=[{'use_sim_time': True}], output='screen',
             condition=IfCondition(LaunchConfiguration('start_controller'))),
    ])
