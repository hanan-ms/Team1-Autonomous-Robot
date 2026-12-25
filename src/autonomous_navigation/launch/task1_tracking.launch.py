"""Task 1 sensing and fused localization; the controller is started after readiness."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

def generate_launch_description():
    description=get_package_share_directory('autonomous_final_description')
    return LaunchDescription([
        DeclareLaunchArgument('spawn_y',default_value='0'),
        DeclareLaunchArgument('view_camera',default_value='true'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',os.path.join(description,'config','fastdds_large_data.xml')),
        GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(description,'launch','gazebo.launch.py')),
            launch_arguments={'world':os.path.join(description,'worlds','task1_lane_following.sdf'),
                              'spawn_y':LaunchConfiguration('spawn_y'),'view_camera':'false'}.items())]),
        Node(package='autonomous_perception',executable='ultrasonic_adapter',parameters=[{'use_sim_time':True}],output='screen'),
        Node(package='autonomous_perception',executable='obstacle_detector',parameters=[{'use_sim_time':True}],output='screen'),
        Node(package='autonomous_perception',executable='task1_lane_detector',parameters=[{'use_sim_time':True}],output='screen'),
        Node(package='autonomous_localization',executable='task1_localizer',
             parameters=[{'use_sim_time':True,'initial_x':0.,'initial_y':0.,'initial_yaw_deg':0.}],output='screen'),
        Node(package='rqt_image_view',executable='rqt_image_view',arguments=['/task1/lane_debug'],condition=IfCondition(LaunchConfiguration('view_camera'))),
    ])
