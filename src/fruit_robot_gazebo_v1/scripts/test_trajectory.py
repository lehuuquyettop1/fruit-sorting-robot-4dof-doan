import json
from pathlib import Path
import numpy as np
from trajectory import *
q0=np.zeros(4); q1=np.array([1.,.5,-1.,-.5]); T=4.
assert np.allclose(cubic(q0,q1,T,0)[0],q0)
assert np.allclose(cubic(q0,q1,T,T)[0],q1)
assert np.allclose(cubic(q0,q1,T,0)[1],0) and np.allclose(cubic(q0,q1,T,T)[1],0)
layout=json.loads((Path(__file__).resolve().parents[1]/'config/layout.json').read_text())
count=0; max_err=0
for f,d in layout.items():
 for a,b in [('pre_pick','pick'),('pick','pre_pick'),('pre_drop','drop'),('drop','pre_drop')]:
  q=nearest(top_down(*d[a]),np.array([0,1,-1,-1.])); path=vertical_path(q,d[b]); assert np.max(abs(forward(path[-1][1])[:3,3]-d[b]))<1e-7
  for t,v,dv in path:
   p=forward(v)[:3,3]; max_err=max(max_err,np.max(abs(p[:2]-np.array(d[b][:2])))); assert np.max(abs(dv))<=.650001
  count+=1
print(f'{count}/20 vertical segments checked, max XY deviation {max_err:.3g} m (sample points only)')

# Regression: reproduce rounded feedback from the orange pre_pick log.
q=nearest(top_down(.2603,-.0994,.2334),np.array([0,1,-1,-1.]))
path=vertical_path(q,layout['orange']['pick'])
assert np.allclose(path[0][1],q,atol=1e-9)
assert np.allclose(forward(path[-1][1]),top_down(*layout['orange']['pick']),atol=1e-7)
print('Orange feedback regression passed')
# Perturb actual joint feedback on every nominal vertical segment.
rng=np.random.default_rng(21); count=0
for f,d in layout.items():
 for a,b in [('pre_pick','pick'),('pick','pre_pick'),('pre_drop','drop'),('drop','pre_drop')]:
  nominal=nearest(top_down(*d[a]),np.array([0,1,-1,-1.]))
  for _ in range(10):
   q=np.clip(nominal+rng.uniform(-.001,.001,4),-LIMITS,LIMITS)
   path=vertical_path(q,d[b]); assert np.allclose(path[0][1],q,atol=1e-8)
   assert np.allclose(forward(path[-1][1]),top_down(*d[b]),atol=1e-7)
   count+=1
print(f'{count}/200 perturbed feedback segments passed')
