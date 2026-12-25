"""Public Task 2 entry: two-lane world, sensors, Markov localization and map route."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from autonomous_navigation.launch_support import ensure_no_running_stack


def generate_launch_description():
    share=get_package_share_directory('autonomous_navigation')
    description=get_package_share_directory('autonomous_final_description')
    controller=Node(package='autonomous_navigation',executable='task2_controller',
        name='task2_controller',output='screen',parameters=[{
            'use_sim_time':True,'full_route':True,'adaptive_speed':True,'experimental_turns':True,
            'cruise_speed':ParameterValue(LaunchConfiguration('cruise_speed'),value_type=float),
            'lane_change_speed':ParameterValue(LaunchConfiguration('lane_change_speed'),value_type=float),
            'turn_rate_limit':.8,
            'finish_distance_m':ParameterValue(LaunchConfiguration('finish_x'),value_type=float),
        }])
    gate=Node(package='autonomous_navigation',executable='startup_gate',
        name='task2_startup_gate',output='screen',parameters=[{'use_sim_time':True,'task':2}])
    def start_when_ready(event,context):
        if event.returncode==0:
            return [controller]
        return [EmitEvent(event=Shutdown(reason='Task 2 sensing/localization not ready'))]
    return LaunchDescription([
        DeclareLaunchArgument('cruise_speed',default_value='0.8'),
        DeclareLaunchArgument('lane_change_speed',default_value='0.75'),
        DeclareLaunchArgument('finish_x',default_value='10.1'),
        DeclareLaunchArgument('view_camera',default_value='true'),
        OpaqueFunction(function=ensure_no_running_stack),
        SetEnvironmentVariable('GZ_PARTITION','autonomous_project_localization'),
        SetEnvironmentVariable('GZ_IP','127.0.0.1'),
        SetEnvironmentVariable('QT_QPA_PLATFORM','xcb'),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',os.path.join(description,'config','fastdds_large_data.xml')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share,'launch','task2_tracking.launch.py')),
            launch_arguments={'spawn_y':'-0.17','start_controller':'false',
                              'view_camera':LaunchConfiguration('view_camera')}.items()),
        Node(package='autonomous_localization',executable='markov_localizer',
             parameters=[{'use_sim_time':True,'initial_x':0.,'initial_y':-.17,'initial_yaw_deg':0.}],output='screen'),
        RegisterEventHandler(OnProcessExit(target_action=gate,on_exit=start_when_ready)),
        gate,
        RegisterEventHandler(OnProcessExit(target_action=controller,
            on_exit=[EmitEvent(event=Shutdown(reason='Task 2 controller exited'))])),
    ])
