# FRUIT_ROBOT_V1 – Gazebo Fortress
Requires ROS 2 Humble, gz_ros2_control, ros_gz_sim, ros_gz_bridge, ros2_controllers, and the previous FRUIT_ROBOT_V1_ALGEBRAIC_IK description package. Keep the original CAD and URDF unchanged; the launch creates the simulation description in memory. Do not run display.launch.py or ik.launch.py in parallel.

1. Build `colcon build --symlink-install --packages-select fruit_robot_gazebo_v1` and source install/setup.bash.
2. Terminal 1: `ros2 launch fruit_robot_gazebo_v1 simulation.launch.py`
3. Terminal 2, after model appears: `ros2 run controller_manager spawner joint_state_broadcaster --controller-manager-timeout 60`, then similarly `arm_controller` and `gripper_controller`. Check `ros2 control list_controllers`.
4. Terminal 3: `ros2 run fruit_robot_gazebo_v1 gazebo_ik.py --ros-args -p use_sim_time:=true`
5. Terminal 4: `ros2 topic pub --once /target_xyz geometry_msgs/msg/Point '{x: 0.30, y: 0.10, z: 0.18}'`
6. `ros2 topic pub --once /gripper_opening std_msgs/msg/Float64 '{data: 0.08}'` (metres).
7. `ros2 run tf2_ros tf2_echo base_link tool0`.

Controller feedback only: this node never publishes joint_states. It rejects incompatible DH poses, out-of-limit solutions, and new goals while the corresponding action is executing. Both fingers are commanded explicitly in the simulation-only URDF; original mimic is left intact on disk. This is a position-interface demonstration, not a tuned torque controller, grasp/contact experiment or collision-aware planner. Initial joint angles are zero in simulation. No fruits, camera or conveyor yet. Runtime integration must be tested on ROS 2 Humble / Fortress.

## Full bundle update
Default command_mode is now `topic`, publishing directly to the controller's joint_trajectory topic. The busy/action behavior described above applies only to optional `-p command_mode:=action`. In topic mode, commands can replace an in-progress trajectory; verify actual joint feedback before issuing another command. The transport change is not runtime-tested here.
