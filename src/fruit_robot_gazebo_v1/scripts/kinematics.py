import numpy as np
from math import sin, cos, atan2, sqrt, pi
L1,L2,L3,L4=.15,.25,.22,.12
LIMITS=np.array([pi,pi/2,3*pi/4,pi])
HOME=np.radians([0,55,-65,-80])
# T_DH = T_tool0 @ C; C = Rx(+pi/2)
C=np.array([[1,0,0,0],[0,0,-1,0],[0,1,0,0],[0,0,0,1]],float)
def dh(t,d,a,alpha):
 c,s,ca,sa=cos(t),sin(t),cos(alpha),sin(alpha)
 return np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1]])
def forward(q):
 return dh(q[0],L1,0,pi/2)@dh(q[1],0,L2,0)@dh(q[2],0,L3,0)@dh(q[3],0,L4,0)
def inverse(T):
 T=np.asarray(T,dtype=float)
 if T.shape!=(4,4) or not np.isfinite(T).all(): return []
 R=T[:3,:3]; p=T[:3,3]; n,s,a=R.T
 if not np.allclose(T[3],[0,0,0,1],atol=1e-8) or not np.allclose(R.T@R,np.eye(3),atol=1e-7) or abs(np.linalg.det(R)-1)>1e-7: return []
 if abs(a[2])>1e-7 or abs(a@p)>1e-7: return []
 q1=atan2(a[0],-a[1]); M=p[0]*cos(q1)+p[1]*sin(q1)-L4*s[2]; N=p[2]-L1-L4*n[2]
 D=(M*M+N*N-L2*L2-L3*L3)/(2*L2*L3)
 if abs(D)>1+1e-9: return []
 D=float(np.clip(D,-1,1)); out=[]
 for sign in (1,-1):
  s3=sign*sqrt(max(0,1-D*D)); q3=atan2(s3,D); U=L2+L3*D; V=L3*s3
  q2=atan2(U*N-V*M,U*M+V*N)
  q4=atan2(n[2]*cos(q2+q3)-s[2]*sin(q2+q3),s[2]*cos(q2+q3)+n[2]*sin(q2+q3))
  q=np.array([q1,q2,q3,q4]); q=(q+pi)%(2*pi)-pi
  if np.all(abs(q)<=LIMITS+1e-9) and np.allclose(forward(q),T,atol=1e-7,rtol=0) and not any(np.linalg.norm(q-v)<1e-7 for v in out): out.append(q)
 return out
def top_down(x,y,z):
 # Generate compatible desired pose, not an IK solver.
 t=atan2(y,x); c,s=cos(t),sin(t)
 return np.array([[0,c,s,x],[0,s,-c,y],[-1,0,0,z],[0,0,0,1]],float)
