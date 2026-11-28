"""Nucleo dinamico del paso 6, conservado sin cambiar sus formulas."""
import numpy as np
from modelo_cinematico import parametros

def geometria(s38=1,s32=-1,es3d=False):
    p=parametros(s38,s32,es3d);p.update(delta38=.038*s38,delta32=.032*s32);return p

def parametros_dyn(p,J0,mp=0.):
    assert J0>0 and mp>=0
    ell=np.array([p['a'],0,p['delta32']])
    return dict(J0=J0,m2=1.070,m3=.300,mp=mp,g=9.81,
                r2=-ell/2,I2=(1.070/12)*((ell@ell)*np.eye(3)-np.outer(ell,ell)),
                r3=np.array([p['b']/2,0,0]),I3=.300*p['b']**2/12*np.diag([0,1,1]),
                rp=np.array([p['b'],0,0]),Bv=np.zeros((3,3)))

def masa_gravedad(q,p,d,detalle=False):
    q1,q2,q3=q;c,s=np.cos(q1),np.sin(q1);beta=q2+q3
    z0=np.array([0,0,1]);z1=np.array([s,-c,0]);O1=np.array([0,0,p['h']])
    R2=np.array([[c*np.cos(q2),-c*np.sin(q2),s],[s*np.cos(q2),-s*np.sin(q2),-c],
                 [np.sin(q2),np.cos(q2),0]])
    R3=np.array([[c*np.cos(beta),-c*np.sin(beta),s],[s*np.cos(beta),-s*np.sin(beta),-c],
                 [np.sin(beta),np.cos(beta),0]])
    E=O1+p['d']*z1+p['a']*R2[:,0]
    C2=E+R2@d['r2'];C3=E+R3@d['r3'];P=E+R3@d['rp']
    V2=np.column_stack([np.cross(z0,C2),np.cross(z1,C2-O1),np.zeros(3)])
    W2=np.column_stack([z0,z1,np.zeros(3)])
    V3=np.column_stack([np.cross(z0,C3),np.cross(z1,C3-O1),np.cross(z1,C3-E)])
    W3=np.column_stack([z0,z1,z1])
    VP=np.column_stack([np.cross(z0,P),np.cross(z1,P-O1),np.cross(z1,P-E)])
    M=d['J0']*np.diag([1,0,0])+d['m2']*(V2.T@V2)+W2.T@(R2@d['I2']@R2.T)@W2
    M=M+d['m3']*(V3.T@V3)+W3.T@(R3@d['I3']@R3.T)@W3+d['mp']*(VP.T@VP)
    M=(M+M.T)/2;gz=np.array([0,0,d['g']])
    G=d['m2']*V2.T@gz+d['m3']*V3.T@gz+d['mp']*VP.T@gz
    U=d['g']*(d['m2']*C2[2]+d['m3']*C3[2]+d['mp']*P[2])
    if detalle:return M,G,U,dict(C2=C2,C3=C3,P=P,E=E,O1=O1,S=O1+p['delta38']*z1,R2=R2,R3=R3)
    return M,G,U

def dinamica(q,qd,p,d):
    M,G,U=masa_gravedad(q,p,d);der=np.zeros((3,3,3));h=1e-20
    for k in range(3):
        qc=np.array(q,dtype=complex);qc[k]+=1j*h
        der[:,:,k]=masa_gravedad(qc,p,d)[0].imag/h
    C=np.zeros((3,3))
    for i in range(3):
        for j in range(3):
            C[i,j]=sum(.5*(der[i,j,k]+der[i,k,j]-der[k,j,i])*qd[k] for k in range(3))
    return M,C,G,U,der

def reducida(q,qd,p,d):
    a,L,dd,b1,b2=p['a'],p['b'],p['d'],p['delta38'],p['delta32']
    m2,m3,mp=d['m2'],d['m3'],d['mp'];A=a*a*(m2/3+m3+mp);B=a*L*(m3/2+mp)
    D=L*L*(m3/3+mp);H=m2*((b1+b2/2)**2+b2*b2/12)+(m3+mp)*dd*dd
    E=a*(m2*(b1/2+b2/3)+dd*(m3+mp));F=dd*L*(m3/2+mp)
    P=d['g']*a*(m2/2+m3+mp);Q=d['g']*L*(m3/2+mp)
    q1,q2,q3=q;v1,v2,v3=qd;beta=q2+q3;c2=np.cos(q2);s2=np.sin(q2);cb=np.cos(beta);sb=np.sin(beta)
    f=d['J0']+H+A*c2*c2+2*B*c2*cb+D*cb*cb
    M=np.array([[f,-E*s2-F*sb,-F*sb],[-E*s2-F*sb,A+2*B*np.cos(q3)+D,B*np.cos(q3)+D],
                [-F*sb,B*np.cos(q3)+D,D]])
    f2=-A*np.sin(2*q2)-2*B*np.sin(2*q2+q3)-D*np.sin(2*beta)
    f3=-2*B*c2*sb-D*np.sin(2*beta)
    v=np.array([f2*v1*v2+f3*v1*v3-E*c2*v2*v2-F*cb*(v2+v3)**2,
                -.5*f2*v1*v1-B*np.sin(q3)*(2*v2*v3+v3*v3),
                -.5*f3*v1*v1+B*np.sin(q3)*v2*v2])
    G=np.array([0,P*c2+Q*cb,Q*cb]);return M,v,G
