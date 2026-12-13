import numpy as np
from kinematics import *
import xml.etree.ElementTree as ET
from pathlib import Path
root=ET.parse(Path(__file__).resolve().parents[1]/'urdf/fruit_robot.urdf').getroot()
joints={j.attrib['name']:j for j in root.findall('joint')}
def urdf_fk(q):
 T=np.eye(4)
 for name,angle in zip(['joint_1','joint_2','joint_3','joint_4','gripper_base_joint','tool_joint'],[*q,0,0]):
  j=joints[name]; O=np.eye(4); O[:3,3]=list(map(float,j.find('origin').attrib['xyz'].split())); T=T@O
  if j.find('axis') is not None:
   a=np.array(list(map(float,j.find('axis').attrib['xyz'].split()))); x,y,z=a; K=np.array([[0,-z,y],[z,0,-x],[-y,x,0]]); A=np.eye(4); A[:3,:3]=np.eye(3)+sin(angle)*K+(1-cos(angle))*(K@K); T=T@A
 return T
rng=np.random.default_rng(42); err=0
for _ in range(1000):
 q=rng.uniform(-LIMITS,LIMITS); T=forward(q); sol=inverse(T); assert sol; assert any(np.max(abs(forward(v)-T))<1e-7 for v in sol); err=max(err,np.max(abs(urdf_fk(q)@C-T)))
assert err<1e-12
T=top_down(.3,.1,.08); assert inverse(T); assert not inverse(top_down(1,0,.08)); assert not inverse(np.eye(4))
print('1000/1000 FK-IK and URDF checks; max matrix residual:',err)
print('Demo matrix:',T.tolist()); print('Demo angles:',[np.degrees(q).tolist() for q in inverse(T)])
