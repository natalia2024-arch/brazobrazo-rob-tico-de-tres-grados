"""Geometria de referencia de los pasos anteriores. Unidades SI."""
import math
import numpy as np
DEG=np.pi/180


def parametros(s38=1,s32=-1,es3d=False):
    return dict(a=math.sqrt(.18**2-.032**2) if es3d else .18,
                b=.181065,h=.0982,d=.038*s38+.032*s32,
                qmin=np.array([-150,-67.5,-135])*DEG,
                qmax=np.array([150,67.5,135])*DEG)

def dh(a,al,d,q):
    c,s,ca,sa=math.cos(q),math.sin(q),math.cos(al),math.sin(al)
    return np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],
                     [0,sa,ca,d],[0,0,0,1.]])

def fk(q,p,geometria=False):
    t1=dh(0,np.pi/2,p['h'],q[0])
    t2=t1@dh(p['a'],0,p['d'],q[1])
    t3=t2@dh(0,0,0,q[2])
    tool=np.array([[1,0,0,p['b']],[0,0,1,0],[0,-1,0,0],[0,0,0,1.]])
    T=t3@tool
    if not geometria:return T
    origins=[np.zeros(3),t1[:3,3],t2[:3,3]]
    axes=[np.array([0,0,1]),t1[:3,2],t2[:3,2]]
    Jg=np.vstack([np.column_stack([np.cross(z,T[:3,3]-o) for z,o in zip(axes,origins)]),
                   np.column_stack(axes)])
    return T,Jg

def jac(q,p):
    q1,q2,q3=q;c1,s1=math.cos(q1),math.sin(q1);b=q2+q3
    rho=p['a']*math.cos(q2)+p['b']*math.cos(b)
    zeta=p['a']*math.sin(q2)+p['b']*math.sin(b)
    x=rho*c1+p['d']*s1;y=rho*s1-p['d']*c1
    Jv=np.array([[-y,-c1*zeta,-c1*p['b']*math.sin(b)],
                 [x,-s1*zeta,-s1*p['b']*math.sin(b)],
                 [0,rho,p['b']*math.cos(b)]])
    Jw=np.array([[0,s1,s1],[0,-c1,-c1],[1,0,0.]])
    return Jv,Jw,np.vstack([Jv,Jw]),rho
