"""Modelo de referencia reutilizado de los pasos 3 y 4. Unidades SI."""
import math
import itertools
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

def wrap(q):
    return np.arctan2(np.sin(q), np.cos(q))

def ik(pos, p, limites=True, qref=None, Rd=None):
    pos = np.asarray(pos, float)
    qref = np.zeros(3) if qref is None else np.asarray(qref, float)
    x, y, z = pos; zz = z-p['h']; r = math.hypot(x, y)
    info = dict(estado='', candidatas=[], base_libre=False,
                rechazos_limites=0, rechazos_orientacion=0)
    if r < abs(p['d'])-1e-10:
        info['estado'] = 'fuera_alcance_radial'; return [], info
    ra = math.sqrt(max(0, (r-abs(p['d']))*(r+abs(p['d']))))
    c3 = (ra*ra+zz*zz-p['a']**2-p['b']**2)/(2*p['a']*p['b'])
    if abs(c3) > 1+1e-10:
        info['estado'] = 'fuera_alcance_longitudes'; return [], info
    c3 = max(-1., min(1., c3))
    if 1-abs(c3) < 32*np.finfo(float).eps:
        c3 = math.copysign(1., c3)
    if math.hypot(ra, zz) < 1e-10 and abs(p['a']-p['b']) < 1e-10:
        info['estado'] = 'familia_hombro_no_enumerada'; return [], info
    s3 = math.sqrt(max(0, 1-c3*c3))
    rhos = [0.] if ra < 1e-10 else [ra, -ra]
    codos = [math.atan2(0, c3)] if s3 < 1e-9 else [math.atan2(s3, c3), math.atan2(-s3, c3)]
    info['base_libre'] = r < 1e-10 and abs(p['d']) < 1e-10
    for rho, q3 in itertools.product(rhos, codos):
        if info['base_libre']:
            if Rd is not None:
                q1 = math.atan2(-Rd[0, 1], Rd[1, 1])
            else:
                q1 = float(np.clip(qref[0], p['qmin'][0], p['qmax'][0])) if limites else qref[0]
        else:
            q1 = math.atan2(y, x)+math.atan2(p['d'], rho)
        q2 = math.atan2(zz, rho)-math.atan2(p['b']*math.sin(q3), p['a']+p['b']*math.cos(q3))
        q = wrap([q1, q2, q3])
        if not any(np.linalg.norm(wrap(q-v)) < 1e-8 for v in info['candidatas']):
            info['candidatas'].append(q)
    Q = []
    for q in info['candidatas']:
        if limites:
            grupos = []
            for i in range(3):
                k0 = math.ceil((p['qmin'][i]-q[i]-1e-9)/(2*np.pi))
                k1 = math.floor((p['qmax'][i]-q[i]+1e-9)/(2*np.pi))
                grupos.append([q[i]+2*np.pi*k for k in range(k0, k1+1)])
            if not all(grupos):
                info['rechazos_limites'] += 1; continue
            equivalentes = itertools.product(*grupos)
        else:
            equivalentes = [q]
        for vals in equivalentes:
            qe = np.array(vals); T = fk(qe, p)
            assert np.linalg.norm(T[:3, 3]-pos) < 1e-9
            if Rd is not None:
                cc = (np.trace(T[:3, :3].T @ Rd)-1)/2
                if math.acos(float(np.clip(cc, -1, 1))) > 1e-6:
                    info['rechazos_orientacion'] += 1; continue
            if not any(np.linalg.norm(qe-v) < 1e-8 for v in Q): Q.append(qe)
    Q.sort(key=lambda v: float(np.sum((v-qref)**2)))
    info['estado'] = ('ok_representantes_base_libre' if info['base_libre'] else 'ok') if Q else 'sin_solucion_tras_restricciones'
    return Q, info
