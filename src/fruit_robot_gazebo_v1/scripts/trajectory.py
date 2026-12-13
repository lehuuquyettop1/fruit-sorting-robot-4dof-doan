"""Cubic time scaling; all angles in rad, positions in metres."""
import numpy as np
from kinematics import inverse, top_down, forward, LIMITS

def cubic(q0,q1,T,t):
    u=np.clip(t/T,0,1); d=np.asarray(q1)-q0
    return q0+d*(3*u*u-2*u**3), d*(6*u-6*u*u)/T, d*(6-12*u)/T**2

J1_BOUNDARY_MARGIN = 0.02

def guard_j1_target(xyz, margin=J1_BOUNDARY_MARGIN, prefer_sign=1):
    """Keep Cartesian target azimuth strictly inside the +/-pi physical stop of joint_1."""
    p = np.array(xyz, dtype=float)
    r = float(np.hypot(p[0], p[1]))
    if r > 1e-6:
        theta = float(np.arctan2(p[1], p[0]))
        if abs(theta) > np.pi - margin:
            sign = 1.0 if prefer_sign >= 0 else -1.0
            theta_safe = sign * (np.pi - margin)
            p[0] = r * np.cos(theta_safe)
            p[1] = r * np.sin(theta_safe)
    return p

def nearest(T,q):
    candidates=[]
    for v in inverse(T):
        group=[v]
        # At the +/- pi endpoint either representation is admissible.
        for j in (0,3):
            extra=[]
            for item in group:
                if abs(abs(item[j])-np.pi)<1e-8:
                    w=item.copy(); w[j]=-w[j]; extra.append(w)
            group.extend(extra)
        candidates.extend(group)
    if not candidates: raise ValueError('No compatible algebraic IK solution')
    return min(candidates,key=lambda v:np.linalg.norm(v-q))

def joint_path(q0,q1,minimum=4.):
    q0=np.asarray(q0); q1=np.asarray(q1)
    if len(q1)==4 and np.any(abs(q1)>LIMITS+1e-8): raise ValueError('joint limit')
    T=max(minimum,1.5*np.max(abs(q1-q0))/.65)
    return [(float(t),*cubic(q0,q1,T,t)[:2]) for t in np.linspace(0,T,int(np.ceil(T*25))+1)]

def vertical_path(q0,goal,minimum=3.):
    start=forward(q0); end=top_down(*goal)
    if np.linalg.norm(start[:2,3]-end[:2,3])>.003 or np.max(abs(start[:3,:3]-end[:3,:3]))>.03: raise ValueError('Vertical segment requires aligned starting pose')
    # Keep the pose compatible with this 4R chain at every sample.
    # Correct small measured XY and pitch deviations smoothly, rather than
    # combining measured translation with an incompatible fixed orientation.
    phi0=np.arctan2(start[2,0],start[2,1])
    dphi=np.arctan2(np.sin(-np.pi/2-phi0),np.cos(-np.pi/2-phi0))
    T=minimum
    for _ in range(5):
        ts=np.linspace(0,T,int(np.ceil(T*25))+1); qs=[]; prev=np.asarray(q0)
        for t in ts:
            p=cubic(start[:3,3],end[:3,3],T,t)[0]
            u=t/T; h=3*u*u-2*u**3
            phi=phi0+dphi*h
            target=top_down(*p)
            # Right multiplication by Rz rotates DH x/y about the fixed DH z.
            beta=phi+np.pi/2; c,s=np.cos(beta),np.sin(beta)
            target[:3,:3]=target[:3,:3]@np.array([[c,-s,0],[s,c,0],[0,0,1]])
            q=nearest(target,prev)
            if not qs and np.max(abs(q-prev))>1e-7:
                raise ValueError('Starting configuration does not match Cartesian branch')
            if np.max(abs(q-prev))>.25: raise ValueError('IK branch discontinuity')
            qs.append(q); prev=q
        qs=np.array(qs); vs=np.gradient(qs,ts,axis=0); vs[0]=vs[-1]=0
        peak=np.max(abs(vs))
        if peak<=.65: return list(zip(ts,qs,vs))
        T*=max(1.2,peak/.6)
    raise ValueError('Cartesian path exceeds velocity bound')
