from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    p = Path(get_package_share_directory('fruit_robot_description'))
    description = (p / 'urdf' / 'fruit_robot.urdf').read_text()
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': description}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui', parameters=[{'robot_description': description, 'zeros.joint_1': 0.0, 'zeros.joint_2': 0.9599311, 'zeros.joint_3': -1.134464, 'zeros.joint_4': -1.3962634, 'zeros.left_finger_joint': 0.04}], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(p / 'rviz' / 'display.rviz')], output='screen')
    ])
