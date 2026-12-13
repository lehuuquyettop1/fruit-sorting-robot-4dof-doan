# FRUIT_ROBOT_V1
ROS 2 Humble visualization package. CAD geometry reconstructed from the supplied FreeCAD macro using CadQuery/OpenCascade, not from a user-exported FCStd file. STEP and STL use mm; URDF uses m. Masses are estimates; inertia is derived from uniform-density mesh geometry scaled to the assigned masses. Mesh collision is preliminary, not validated for Gazebo. Right finger mimics left in RViz; physics/controller support must be configured separately.

Copy the fruit_robot_description folder into ~/fruit_sorting_ws/src (back up the existing package first). Then:

    source /opt/ros/humble/setup.bash
    cd ~/fruit_sorting_ws
    colcon build --symlink-install --packages-select fruit_robot_description
    source install/setup.bash
    ros2 launch fruit_robot_description display.launch.py

The CAD macro is included for FreeCAD editing. The optional CadQuery generator requires cadquery, trimesh, numpy; it is not required to run ROS. URDF and Xacro files contain the same static XML (Xacro accepts plain URDF). No Gazebo control plugin is included yet.

## Algebraic IK update (DH alpha1 = +90 degrees)
J2–J4 axes reversed; CAD unchanged. Stop display.launch.py before ik.launch.py.
Run `python3 scripts/test_kinematics.py` from package directory for offline checks.
`ros2 launch fruit_robot_description ik.launch.py` publishes simulated joint states only (no Gazebo controller).
`/target_matrix`: std_msgs/Float64MultiArray, 16 row-major entries of DH T04, positions in meters.
`/target_xyz`: geometry_msgs/Point, meters, creates a compatible top-down pose.
T_DH = T_tool0 Rx(+pi/2). No collision checking. Gripper fixed open at 80 mm.
