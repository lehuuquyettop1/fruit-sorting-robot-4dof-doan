#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point
from std_msgs.msg import Float64MultiArray, Float64
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from kinematics import inverse, forward, top_down

ARM=['joint_1','joint_2','joint_3','joint_4']
FINGERS=['left_finger_joint','right_finger_joint']

class GazeboIK(Node):
    def __init__(self):
        super().__init__('gazebo_algebraic_ik')
        self.positions={}
        self.declare_parameter('command_mode', 'topic')
        self.mode=self.get_parameter('command_mode').value
        if self.mode not in ('topic','action'):
            raise ValueError('command_mode must be topic or action')
        self.publishers_by_key={
            'arm': self.create_publisher(JointTrajectory,'/arm_controller/joint_trajectory',10),
            'gripper': self.create_publisher(JointTrajectory,'/gripper_controller/joint_trajectory',10),
        }
        self.arm=ActionClient(self,FollowJointTrajectory,'/arm_controller/follow_joint_trajectory')
        self.grip=ActionClient(self,FollowJointTrajectory,'/gripper_controller/follow_joint_trajectory')
        self.busy={'arm':False,'gripper':False}
        self.create_subscription(JointState,'/joint_states',self.state,qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray,'/target_matrix',self.matrix,10)
        self.create_subscription(Point,'/target_xyz',self.xyz,10)
        self.create_subscription(Float64,'/gripper_opening',self.opening,10)
        self.get_logger().info('Command mode: '+self.mode)
        self.get_logger().info('Ready after controllers activate. Targets in metres; matrix row-major DH; gripper opening in metres.')
    def state(self,msg):
        self.positions.update(zip(msg.name,msg.position))
    def matrix(self,msg):
        if len(msg.data)!=16:
            self.get_logger().error('Expected 16 numbers'); return
        self.solve(np.array(msg.data).reshape(4,4))
    def xyz(self,msg):
        self.solve(top_down(msg.x,msg.y,msg.z))
    def solve(self,T):
        if not all(j in self.positions for j in ARM):
            self.get_logger().warning('No joint feedback yet'); return
        solutions=inverse(T)
        if not solutions:
            self.get_logger().warning('No compatible IK solution within joint limits'); return
        current=np.array([self.positions[j] for j in ARM])
        goal=min(solutions,key=lambda q:np.linalg.norm(q-current))
        duration=max(3.,float(np.max(abs(goal-current)))*2.)
        self.get_logger().info('Goal deg: '+str(np.degrees(goal))+'; FK residual: '+str(np.max(abs(forward(goal)-T))))
        self.send('arm',self.arm,ARM,goal,duration)
    def opening(self,msg):
        value=msg.data
        if not math.isfinite(value) or not 0<=value<=.1:
            self.get_logger().warning('Opening must be 0..0.1 m'); return
        if not all(j in self.positions for j in FINGERS):
            self.get_logger().warning('No finger feedback yet'); return
        self.send('gripper',self.grip,FINGERS,[value/2,value/2],2.)
    def send(self,key,client,names,values,duration):
        if self.mode == 'topic':
            pub=self.publishers_by_key[key]
            if pub.get_subscription_count() == 0:
                self.get_logger().warning(key+' trajectory topic has no subscriber; retry after controller starts'); return
            traj=JointTrajectory(); traj.joint_names=list(names)
            point=JointTrajectoryPoint(); point.positions=[float(v) for v in values]
            ns=int(duration*1e9); point.time_from_start.sec=ns//1000000000; point.time_from_start.nanosec=ns%1000000000
            traj.points=[point]; pub.publish(traj)
            self.get_logger().info(f'{key}: trajectory published, duration={duration:.2f}s; verify joint feedback')
            return
        if self.busy[key] or not client.server_is_ready():
            self.get_logger().warning(key+' busy or controller not active'); return
        goal=FollowJointTrajectory.Goal(); goal.trajectory.joint_names=names
        point=JointTrajectoryPoint(); point.positions=[float(v) for v in values]
        point.velocities=[0.]*len(names)
        ns=int(duration*1e9); point.time_from_start.sec=ns//1000000000; point.time_from_start.nanosec=ns%1000000000
        goal.trajectory.points=[point]; self.busy[key]=True
        future=client.send_goal_async(goal)
        future.add_done_callback(lambda f:self.accepted(key,f))
    def accepted(self,key,f):
        try:
            handle=f.result()
            if not handle.accepted: raise RuntimeError('Goal rejected')
            handle.get_result_async().add_done_callback(lambda r:self.finished(key,r))
        except Exception as e:
            self.busy[key]=False; self.get_logger().error(str(e))
    def finished(self,key,f):
        self.busy[key]=False
        try:
            result=f.result(); self.get_logger().info(f'{key}: status={result.status}, error_code={result.result.error_code}, {result.result.error_string}')
        except Exception as e: self.get_logger().error(str(e))

def main():
    rclpy.init(); node=GazeboIK()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
