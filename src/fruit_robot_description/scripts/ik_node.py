#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Point
from kinematics import HOME, inverse, forward, top_down
class IKNode(Node):
 def __init__(self):
  super().__init__('algebraic_ik')
  self.q=HOME.copy(); self.start=self.q.copy(); self.goal=self.q.copy(); self.tick=100; self.steps=100
  self.pub=self.create_publisher(JointState,'joint_states',10)
  self.create_subscription(Float64MultiArray,'target_matrix',self.matrix,10)
  self.create_subscription(Point,'target_xyz',self.xyz,10)
  self.create_timer(.02,self.update)
  self.get_logger().info('Ready: /target_matrix (DH row-major 16), /target_xyz (m, top-down)')
 def matrix(self,msg):
  if len(msg.data)!=16:
   self.get_logger().error('Expected 16 numbers'); return
  self.solve(np.array(msg.data).reshape(4,4))
 def xyz(self,msg): self.solve(top_down(msg.x,msg.y,msg.z))
 def solve(self,T):
  sol=inverse(T)
  if not sol:
   self.get_logger().warning('No compatible IK solution within joint limits'); return
  self.start=self.q.copy(); self.goal=min(sol,key=lambda q:np.linalg.norm(q-self.q)); self.tick=0
  self.steps=max(100,int(np.ceil(1.5*np.max(abs(self.goal-self.start))/.02)))
  self.get_logger().info('Goal deg: '+str(np.degrees(self.goal))+'; FK max error: '+str(np.max(abs(forward(self.goal)-T))))
 def update(self):
  self.tick=min(self.tick+1,self.steps); t=self.tick/self.steps; f=t*t*(3-2*t)
  self.q=self.start+f*(self.goal-self.start)
  m=JointState(); m.header.stamp=self.get_clock().now().to_msg(); m.name=['joint_1','joint_2','joint_3','joint_4','left_finger_joint']; m.position=[float(v) for v in self.q]+[.04]; self.pub.publish(m)
def main():
 rclpy.init(); node=IKNode()
 try: rclpy.spin(node)
 except KeyboardInterrupt: pass
 finally:
  node.destroy_node()
  if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
