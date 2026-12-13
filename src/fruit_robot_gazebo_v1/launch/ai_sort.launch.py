from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def sorter(context):
    output = Path(LaunchConfiguration('output').perform(context)).resolve()
    output.mkdir(parents=True,exist_ok=True)
    return [Node(
        package='fruit_robot_gazebo_v1', executable='ai_sort.py', output='screen',
        parameters=[{'use_sim_time':True, 'output':str(output),
                     'stage_csv':str(output/'stages.csv'), 'weights':LaunchConfiguration('weights'),
                     'device':LaunchConfiguration('device'),
                     'count':ParameterValue(LaunchConfiguration('count'),value_type=int)}])]


def generate_launch_description():
    pkg=Path(get_package_share_directory('fruit_robot_gazebo_v1'))
    return LaunchDescription([
        DeclareLaunchArgument('weights',default_value=str(pkg/'models/yolov8n_v26.pt')),
        DeclareLaunchArgument('world',default_value=str(pkg/'worlds/fruit_sorting.sdf')),
        DeclareLaunchArgument('output',default_value='experiments/live_'+datetime.now().strftime('%Y%m%d_%H%M%S')),
        DeclareLaunchArgument('device',default_value='cpu'),
        DeclareLaunchArgument('count',default_value='5'),
        DeclareLaunchArgument('headless',default_value='true'),
        DeclareLaunchArgument('viz',default_value='false'),
        SetEnvironmentVariable('ROS_DOMAIN_ID','56'),
        SetEnvironmentVariable('IGN_PARTITION','fruit_robot_v26'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(pkg/'launch/sorting_scene.launch.py')),
                                 launch_arguments={'headless':LaunchConfiguration('headless'),
                                                   'world':LaunchConfiguration('world'),
                                                   'camera':'true'}.items()),
        Node(package='fruit_robot_gazebo_v1', executable='detection_viewer.py', output='screen',
             condition=IfCondition(LaunchConfiguration('viz')),
             parameters=[{'use_sim_time':True}]),
        OpaqueFunction(function=sorter),
    ])
