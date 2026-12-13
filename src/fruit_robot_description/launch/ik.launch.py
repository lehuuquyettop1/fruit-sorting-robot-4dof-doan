from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
 p=Path(get_package_share_directory('fruit_robot_description'))
 return LaunchDescription([
  Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':(p/'urdf/fruit_robot.urdf').read_text()}]),
  Node(package='fruit_robot_description',executable='ik_node.py',output='screen'),
  Node(package='rviz2',executable='rviz2',arguments=['-d',str(p/'rviz/display.rviz')])])
