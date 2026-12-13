import cadquery as cq, pathlib, trimesh, numpy as np, xml.etree.ElementTree as E, shutil
p=pathlib.Path(__file__).resolve().parents[1]
def box(x,y,z,dx,dy,dz): return cq.Solid.makeBox(dx,dy,dz,cq.Vector(x,y,z))
def cy(x,y,z,r,h): return cq.Solid.makeCylinder(r,h,cq.Vector(x,y,z),cq.Vector(0,1,0))
def cz(r,h): return cq.Solid.makeCylinder(r,h)
def union(*s): return s[0].fuse(*s[1:]).clean()
def arm(l,w,h,r,e): return union(box(0,-w/2,-h/2,l,w,h),cy(0,-w/2,0,r,w),cy(l,-w/2,0,e,w))
parts=[('base_link',cz(100,30),2),('shoulder_link',union(cz(50,90),box(-30,-43,80,60,86,15),box(-29,-43,90,58,12,30),box(-29,31,90,58,12,30),cy(0,-43,120,30,12),cy(0,31,120,30,12)),.8),('upper_arm_link',arm(250,54,42,29,28).cut(box(218,-16,-35,65,32,70)).clean(),.65),('forearm_link',arm(220,28,32,26,22),.45),('wrist_link',union(box(18,-23,-16,42,46,32),box(-8,-23,-16,32,8,32),box(-8,15,-16,32,8,32),cy(0,-23,0,22,8),cy(0,15,0,22,8)),.2),('gripper_base_link',box(0,-66,-17,25,132,34),.15),('left_finger_link',box(12,-6,-12,53,12,24),.04),('right_finger_link',box(12,-6,-12,53,12,24),.04)]
r=E.Element('robot',name='fruit_robot_v1'); E.SubElement(r,'link',name='world')
def sub(e,t,**kw): return E.SubElement(e,t,{k:str(v) for k,v in kw.items()})
def vec(a): return ' '.join(f'{x:.9g}' for x in a)
for i,(n,s,m) in enumerate(parts):
 assert s.isValid() and s.Volume()>0,n
 cq.exporters.export(s,str(p/'cad'/f'{n}.step')); cq.exporters.export(s,str(p/'meshes'/f'{n}.stl'),tolerance=.15,angularTolerance=.15)
 mesh=trimesh.load(p/'meshes'/f'{n}.stl',force='mesh'); mesh.apply_scale(.001); assert mesh.is_watertight and mesh.volume>0,n
 l=sub(r,'link',name=n); inert=sub(l,'inertial'); sub(inert,'origin',xyz=vec(mesh.center_mass),rpy='0 0 0'); sub(inert,'mass',value=m); I=mesh.moment_inertia*m/mesh.volume; sub(inert,'inertia',**{k:f'{I[a,b]:.10g}' for k,a,b in [('ixx',0,0),('ixy',0,1),('ixz',0,2),('iyy',1,1),('iyz',1,2),('izz',2,2)]}); assert np.linalg.eigvalsh(I).min()>0
 for tag in ['visual','collision']:
  el=sub(l,tag); g=sub(el,'geometry'); sub(g,'mesh',filename=f'package://fruit_robot_description/meshes/{n}.stl',scale='0.001 0.001 0.001')
  if tag=='visual': sub(sub(el,'material',name=n+'_color'),'color',rgba=['.25 .28 .32 1','.55 .58 .62 1','.12 .36 .82 1','.12 .36 .82 1','.55 .58 .62 1','.25 .28 .32 1','.94 .48 .12 1','.94 .48 .12 1'][i])
 print(n,mesh.is_watertight,mesh.volume)
sub(r,'link',name='tool0')
def joint(n,t,a,b,xyz,axis=None,lo=None,hi=None,eff=30,vel=2):
 j=sub(r,'joint',name=n,type=t);sub(j,'parent',link=a);sub(j,'child',link=b);sub(j,'origin',xyz=vec(xyz),rpy='0 0 0');
 if axis: sub(j,'axis',xyz=vec(axis));sub(j,'limit',lower=lo,upper=hi,effort=eff,velocity=vel);sub(j,'dynamics',damping=.2,friction=.02)
 return j
joint('world_joint','fixed','world','base_link',[0,0,0]); joint('joint_1','revolute','base_link','shoulder_link',[0,0,.03],[0,0,1],-np.pi,np.pi);joint('joint_2','revolute','shoulder_link','upper_arm_link',[0,0,.12],[0,1,0],-np.pi/2,np.pi/2);joint('joint_3','revolute','upper_arm_link','forearm_link',[.25,0,0],[0,1,0],-3*np.pi/4,3*np.pi/4);joint('joint_4','revolute','forearm_link','wrist_link',[.22,0,0],[0,1,0],-np.pi,np.pi,10);joint('gripper_base_joint','fixed','wrist_link','gripper_base_link',[.06,0,0]);joint('left_finger_joint','prismatic','gripper_base_link','left_finger_link',[0,.006,0],[0,1,0],0,.05,15,.1);j=joint('right_finger_joint','prismatic','gripper_base_link','right_finger_link',[0,-.006,0],[0,-1,0],0,.05,15,.1);sub(j,'mimic',joint='left_finger_joint',multiplier=1,offset=0);joint('tool_joint','fixed','gripper_base_link','tool0',[.06,0,0]);E.indent(r); E.ElementTree(r).write(p/'urdf/fruit_robot.urdf',encoding='utf-8',xml_declaration=True);shutil.copy(p/'urdf/fruit_robot.urdf',p/'urdf/fruit_robot.urdf.xacro')
