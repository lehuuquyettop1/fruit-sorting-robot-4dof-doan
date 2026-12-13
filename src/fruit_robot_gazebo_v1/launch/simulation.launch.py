import os
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def simulation_description(description_dir, config):
    root = ET.parse(description_dir / 'urdf/fruit_robot.urdf').getroot()
    # Fail early if the old, opposite-sign URDF is installed.
    for name in ('joint_2', 'joint_3', 'joint_4'):
        axis = root.find(f"joint[@name='{name}']/axis").get('xyz')
        if tuple(map(float, axis.split())) != (0., -1., 0.):
            raise RuntimeError('Install the ALGEBRAIC_IK description update first: '+name)
    # Absolute mesh URIs avoid resource lookup ambiguity in Fortress.
    for mesh in root.iter('mesh'):
        uri = mesh.get('filename')
        if uri.startswith('package://fruit_robot_description/'):
            path = description_dir / uri.split('/', 3)[3]
            if not path.is_file():
                raise RuntimeError('Missing mesh: '+str(path))
            mesh.set('filename', path.as_uri())
    # Both fingers are explicitly commanded in simulation, avoiding version-specific mimic behavior.
    right = root.find("joint[@name='right_finger_joint']")
    mimic = right.find('mimic')
    if mimic is not None:
        right.remove(mimic)
    rc = ET.SubElement(root, 'ros2_control', name='GazeboSystem', type='system')
    ET.SubElement(ET.SubElement(rc, 'hardware'), 'plugin').text = 'gz_ros2_control/GazeboSimSystem'
    for name, initial in zip(['joint_1','joint_2','joint_3','joint_4','left_finger_joint','right_finger_joint'], [0,0,0,0,.04,.04]):
        j = ET.SubElement(rc, 'joint', name=name)
        ET.SubElement(j, 'command_interface', name='position')
        state = ET.SubElement(j, 'state_interface', name='position')
        ET.SubElement(state, 'param', name='initial_value').text = str(initial)
        ET.SubElement(j, 'state_interface', name='velocity')
    gz = ET.SubElement(root, 'gazebo')
    plugin = ET.SubElement(gz, 'plugin', filename='gz_ros2_control-system', name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    ET.SubElement(plugin, 'parameters').text = str(config)
    return ET.tostring(root, encoding='unicode')


def generate_launch_description():
    pkg = Path(get_package_share_directory('fruit_robot_gazebo_v1'))
    desc = Path(get_package_share_directory('fruit_robot_description'))
    urdf = simulation_description(desc, pkg/'config/controllers.yaml')
    gz = Path(get_package_share_directory('ros_gz_sim'))
    return LaunchDescription([
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', str(desc.parent)+os.pathsep+os.environ.get('IGN_GAZEBO_RESOURCE_PATH','')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':'-r -v 3 '+str(pkg/'worlds/robot_lab.sdf')}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description':urdf,'use_sim_time':True}], output='screen'),
        Node(package='ros_gz_sim', executable='create', arguments=['-world','robot_lab','-name','fruit_robot_v1','-topic','robot_description'], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d',str(desc/'rviz/display.rviz')], parameters=[{'use_sim_time':True}], output='screen'),
    ])
