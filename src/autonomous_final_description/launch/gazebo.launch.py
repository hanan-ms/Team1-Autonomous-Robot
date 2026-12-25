"""Run the final CAD robot and one bundled track in Gazebo Harmonic."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('autonomous_final_description')
    gz_share = get_package_share_directory('ros_gz_sim')
    robot_file = os.path.join(share, 'urdf', 'robot.urdf')
    with open(robot_file, encoding='utf-8') as stream:
        description = stream.read()
    resource_path = os.pathsep.join(filter(None, [
        os.path.dirname(share), os.environ.get('GZ_SIM_RESOURCE_PATH')]))
    world = LaunchConfiguration('world')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'task1_lane_following.sdf')),
        DeclareLaunchArgument('world_name', default_value='empty'),
        DeclareLaunchArgument('spawn_x', default_value='0'),
        DeclareLaunchArgument('spawn_y', default_value='0'),
        DeclareLaunchArgument('spawn_z', default_value='0.03'),
        DeclareLaunchArgument('view_camera', default_value='true'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz_share, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r "', world, '" --render-engine ogre'],
                'on_exit_shutdown': 'true',
            }.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}],
             output='screen'),
        Node(package='ros_gz_sim', executable='create', output='screen', arguments=[
            '-world', LaunchConfiguration('world_name'), '-file', robot_file,
            '-name', 'autonomous_final_robot', '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'), '-z', LaunchConfiguration('spawn_z')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             additional_env={'FASTRTPS_DEFAULT_PROFILES_FILE':
                             os.path.join(share, 'config', 'fastdds_large_data.xml')},
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                          'use_sim_time': True}]),
        Node(package='rqt_image_view', executable='rqt_image_view', arguments=['/camera/image_raw'],
             condition=IfCondition(LaunchConfiguration('view_camera'))),
    ])
