"""Paso 4: comprobacion y figuras del modelo propuesto 3R.
Python 3 + numpy, sympy, matplotlib. No se comunica con hardware.
"""
from pathlib import Path
import csv
import itertools
import json
import math
import numpy as np
import sympy as sp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
FIG=ROOT/'figuras'; OUT=ROOT/'verificacion'; DEG=np.pi/180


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


def cerrada(Q,p):
    q1,q2,q3=Q
    rho=p['a']*np.cos(q2)+p['b']*np.cos(q2+q3)
    zeta=p['a']*np.sin(q2)+p['b']*np.sin(q2+q3)
    return np.array([rho*np.cos(q1)+p['d']*np.sin(q1),
                     rho*np.sin(q1)-p['d']*np.cos(q1),p['h']+zeta])


def tiene_inversa(pos,p):
    x,y,z=pos;r=math.hypot(x,y)
    if r<abs(p['d'])-1e-10:return False
    ra=math.sqrt(max(0,r*r-p['d']**2));zz=z-p['h']
    c=(ra*ra+zz*zz-p['a']**2-p['b']**2)/(2*p['a']*p['b'])
    if abs(c)>1+1e-10:return False
    c=float(np.clip(c,-1,1))
    if 1-abs(c)<32*np.finfo(float).eps:c=math.copysign(1,c)
    for rho,sg in itertools.product([ra,-ra],[1,-1]):
        q3=math.atan2(sg*math.sqrt(max(0,1-c*c)),c)
        q2=math.atan2(zz,rho)-math.atan2(p['b']*math.sin(q3),p['a']+p['b']*math.cos(q3))
        q1=math.atan2(y,x)+math.atan2(p['d'],rho)
        q=np.arctan2(np.sin([q1,q2,q3]),np.cos([q1,q2,q3]))
        opciones=[]
        for i in range(3):
            lo=math.ceil((p['qmin'][i]-q[i]-1e-9)/(2*np.pi))
            hi=math.floor((p['qmax'][i]-q[i]+1e-9)/(2*np.pi))
            opciones.append([q[i]+2*np.pi*k for k in range(lo,hi+1)])
        if all(opciones):return True
    return False


def simbolico():
    q1,q2,q3,a,b,d,h=sp.symbols('q1 q2 q3 a b d h',real=True)
    r=a*sp.cos(q2)+b*sp.cos(q2+q3);z=a*sp.sin(q2)+b*sp.sin(q2+q3)
    x=r*sp.cos(q1)+d*sp.sin(q1);y=r*sp.sin(q1)-d*sp.cos(q1)
    pos=sp.Matrix([x,y,h+z])
    Jv=sp.Matrix([[-y,-sp.cos(q1)*z,-sp.cos(q1)*b*sp.sin(q2+q3)],
                  [x,-sp.sin(q1)*z,-sp.sin(q1)*b*sp.sin(q2+q3)],
                  [0,r,b*sp.cos(q2+q3)]])
    assert sp.simplify(pos.jacobian([q1,q2,q3])-Jv)==sp.zeros(3)
    assert sp.trigsimp(sp.expand_trig(Jv.det()+r*a*b*sp.sin(q3)))==0
    Rz=sp.Matrix([[sp.cos(q1),-sp.sin(q1),0],[sp.sin(q1),sp.cos(q1),0],[0,0,1]])
    beta=q2+q3
    Ry=sp.Matrix([[sp.cos(beta),0,-sp.sin(beta)],[0,1,0],[sp.sin(beta),0,sp.cos(beta)]])
    R=Rz*Ry; Jw=sp.Matrix([[0,sp.sin(q1),sp.sin(q1)],[0,-sp.cos(q1),-sp.cos(q1)],[1,0,0]])
    for i,q in enumerate([q1,q2,q3]):
        S=sp.simplify(R.diff(q)*R.T)
        w=sp.Matrix([S[2,1],S[0,2],S[1,0]])
        assert sp.simplify(w-Jw[:,i])==sp.zeros(3,1)
    return dict(derivada_posicion=True,determinante=True,velocidad_angular=True)


def limites_analiticos(p):
    # Validos para los intervalos simetricos provisionales comunicados.
    ellmin=math.sqrt(p['a']**2+p['b']**2+2*p['a']*p['b']*math.cos(135*DEG))
    return dict(a2_mm=1000*p['a'],d_mm=1000*p['d'],
                r_min_mm=1000*abs(p['d']),
                r_max_mm=1000*math.hypot(p['a']+p['b'],p['d']),
                z_min_mm=1000*(p['h']-p['a']*math.sin(67.5*DEG)-p['b']),
                z_max_mm=1000*(p['h']+p['a']*math.sin(67.5*DEG)+p['b']),
                ell_min_mm=1000*ellmin,
                distancia_O1_min_mm=1000*math.hypot(ellmin,p['d']))


def metricas(q,p):
    Jv,Jw,J,rho=jac(q,p);s=np.linalg.svd(Jv,compute_uv=False)
    return dict(q_deg=(np.array(q)/DEG).tolist(),rho_mm=1000*rho,
                Jv=Jv.tolist(),Jw=Jw.tolist(),sigma_m_rad=s.tolist(),
                condicion=float(s[0]/s[-1]) if s[-1]>1e-12 else None,
                manipulabilidad_m3=float(np.prod(s)),
                rango_posicion=int(np.linalg.matrix_rank(Jv,tol=1e-12)),
                rango_completo=int(np.linalg.matrix_rank(J,tol=1e-12)))


def graficas(p,Q,P):
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10})
    rng=np.random.default_rng(20261128);inds=rng.choice(P.shape[1],60000,replace=False)
    fig=plt.figure(figsize=(8.4,6.2),layout='constrained');ax=fig.add_subplot(111,projection='3d')
    v=P[:,inds]*1000
    sc=ax.scatter(*v,c=v[2],s=.8,alpha=.32,cmap='viridis',rasterized=True)
    xx,yy=np.meshgrid([-380,380],[-380,380])
    ax.plot_surface(xx,yy,np.zeros_like(xx),alpha=.09,color='#485b6b',shade=False)
    ax.text(300,-320,0,'z = 0',color='#283e50')
    ax.set(xlabel='x [mm]',ylabel='y [mm]',zlabel='z [mm]',
           title='Espacio geométrico muestreado: d = +6 mm',
           xlim=(-390,390),ylim=(-390,390),zlim=(-280,480))
    ax.set_box_aspect((1,1,1));ax.view_init(elev=22,azim=38)
    fig.colorbar(sc,ax=ax,shrink=.67,pad=.06,label='Altura terminal z [mm]')
    fig.savefig(FIG/'espacio_3d.pdf',bbox_inches='tight',dpi=200)
    fig.savefig(FIG/'espacio_3d.png',bbox_inches='tight',dpi=180);plt.close(fig)

    u=np.linspace(p['qmin'][1],p['qmax'][1],181)
    v=np.linspace(p['qmin'][2],p['qmax'][2],241)
    q2,q3=np.meshgrid(u,v,indexing='ij');beta=q2+q3
    rho=p['a']*np.cos(q2)+p['b']*np.cos(beta)
    zeta=p['a']*np.sin(q2)+p['b']*np.sin(beta)
    j=np.zeros(q2.shape+(3,3));j[...,0,0]=p['d'];j[...,0,1]=-zeta
    j[...,0,2]=-p['b']*np.sin(beta);j[...,1,0]=rho
    j[...,2,1]=rho;j[...,2,2]=p['b']*np.cos(beta)
    sm=np.linalg.svd(j,compute_uv=False)[...,-1]*1000
    fig,axs=plt.subplots(1,2,figsize=(11.4,4.8),layout='constrained')
    ax=axs[0];ax.scatter(rho.ravel()*1000,zeta.ravel()*1000,s=.3,color='#216399',alpha=.3,rasterized=True)
    theta=np.linspace(p['qmin'][1],p['qmax'][1],500)
    ax.plot(1000*(p['a']+p['b'])*np.cos(theta),1000*(p['a']+p['b'])*np.sin(theta),
            color='#c63325',lw=1.5,label='q3 = 0')
    for sg in [-1,1]:
        beta0=sg*np.arccos(-p['a']*np.cos(theta)/p['b'])
        q30=beta0-theta;sel=(q30>=p['qmin'][2])&(q30<=p['qmax'][2])
        z0=p['a']*np.sin(theta[sel])+p['b']*np.sin(beta0[sel])
        ax.plot(np.zeros_like(z0),1000*z0,color='#ab247e',lw=2,
                label='rho = 0' if sg==1 else None)
    ax.axhline(-p['h']*1000,color='black',ls=':',lw=1,label='z = 0')
    ax.set(xlabel=r'$\rho$ [mm]',ylabel=r'$z-h$ [mm]',title='a) Imagen muestreada del plano de elevación')
    ax.set_aspect('equal');ax.grid(alpha=.18);ax.legend(loc='center',bbox_to_anchor=(.38,.50),fontsize=8)
    ax=axs[1];cm=ax.pcolormesh(v/DEG,u/DEG,sm,shading='auto',cmap='viridis',rasterized=True)
    ax.contour(q3/DEG,q2/DEG,rho,levels=[0],colors=['#ef62bd'],linewidths=1.6)
    ax.axvline(0,color='#e73b2d',lw=1.3)
    ax.set(xlabel='q3 [grados]',ylabel='q2 [grados]',title=r'b) $\sigma_{\min}(J_v)$ en el dominio articular')
    fig.colorbar(cm,ax=ax,label=r'$\sigma_{\min}$ [mm/rad]',shrink=.85)
    fig.savefig(FIG/'plano_singularidades.pdf',bbox_inches='tight',dpi=200)
    fig.savefig(FIG/'plano_singularidades.png',bbox_inches='tight',dpi=180);plt.close(fig)

    q3rad=math.acos(-p['a']*math.cos(30*DEG)/p['b'])-30*DEG
    angles=np.unique(np.r_[np.linspace(-135,135,901)*DEG,q3rad])
    values=[];kap=[];mani=[]
    for q3v in angles:
        Jv,_,_,_=jac([20*DEG,30*DEG,q3v],p);sv=np.linalg.svd(Jv,compute_uv=False)
        values.append(sv);kap.append(sv[0]/sv[-1] if sv[-1]>1e-12 else np.nan);mani.append(np.prod(sv))
    values=np.array(values)
    fig,axs=plt.subplots(3,1,figsize=(8.8,7.6),sharex=True,layout='constrained')
    for i,label in enumerate(['máxima','intermedia','mínima']):axs[0].plot(angles/DEG,1000*values[:,i],label=label)
    axs[0].set_ylabel('sigma [mm/rad]');axs[0].legend(loc='upper right')
    axs[0].set_title('Barrido del codo: q1 = 20°, q2 = 30°, d = +6 mm')
    axs[1].semilogy(angles/DEG,kap,color='#125f93');axs[1].set_ylabel('Condición κ')
    axs[1].set_ylim(1,1e5)
    axs[2].plot(angles/DEG,mani,color='#125f93');axs[2].set_ylabel('w [m³]');axs[2].set_xlabel('q3 [grados]')
    for ax in axs:
        ax.grid(alpha=.25);ax.axvline(0,color='#c63325',ls='--',lw=1)
        ax.axvline(q3rad/DEG,color='#ab247e',ls='--',lw=1)
        ax.set_xlim(-135,135)
    axs[1].text(4,2e4,'q3 = 0',color='#c63325',fontsize=9)
    axs[1].text(q3rad/DEG-3,2e4,'rho = 0',color='#ab247e',fontsize=9,ha='right')
    fig.savefig(FIG/'metricas_jacobiano.pdf',bbox_inches='tight')
    fig.savefig(FIG/'metricas_jacobiano.png',bbox_inches='tight',dpi=180);plt.close(fig)
    return q3rad/DEG


def main():
    OUT.mkdir(exist_ok=True);FIG.mkdir(exist_ok=True)
    sym=simbolico();rng=np.random.default_rng(20261128)
    errors=dict(Jv_diferencias_m_rad=0.,Jv_productos_cruzados_m_rad=0.,Jw_ejes=0.,Jw_derivada_R=0.,determinante=0.,
                velocidad_lineal_m_s=0.,potencia_W=0.,invariancia_sigma_q1=0.)
    delta=1e-6;n=0
    for es3d in [False,True]:
        for s38,s32 in [(1,1),(1,-1),(-1,1),(-1,-1)]:
            p=parametros(s38,s32,es3d)
            for k in range(250):
                q=rng.uniform(p['qmin'],p['qmax']);T,Jg=fk(q,p,True)
                Jv,Jw,J,rho=jac(q,p);D=np.zeros((3,3));W=D.copy()
                for i in range(3):
                    dq=np.eye(3)[i]*delta;Tp=fk(q+dq,p);Tm=fk(q-dq,p)
                    D[:,i]=(Tp[:3,3]-Tm[:3,3])/(2*delta)
                    S=((Tp[:3,:3]-Tm[:3,:3])/(2*delta))@T[:3,:3].T
                    S=(S-S.T)/2;W[:,i]=[S[2,1],S[0,2],S[1,0]]
                qd=rng.normal(size=3);carga=rng.normal(size=6)
                vel=(fk(q+delta*qd,p)[:3,3]-fk(q-delta*qd,p)[:3,3])/(2*delta)
                J0=jac([0,q[1],q[2]],p)[0]
                err=[np.linalg.norm(Jv-D),np.linalg.norm(Jv-Jg[:3]),np.linalg.norm(Jw-Jg[3:]),np.linalg.norm(Jw-W),
                     abs(np.linalg.det(Jv)+rho*p['a']*p['b']*math.sin(q[2])),
                     np.linalg.norm(vel-Jv@qd),abs(qd@(J.T@carga)-(J@qd)@carga),
                     np.linalg.norm(np.linalg.svd(Jv,compute_uv=False)-np.linalg.svd(J0,compute_uv=False))]
                for key,value in zip(errors,err):errors[key]=max(errors[key],float(value))
                assert np.linalg.matrix_rank(J,tol=1e-12)==3
                n+=1
    assert errors['Jv_diferencias_m_rad']<1e-8 and errors['Jw_derivada_R']<1e-8
    assert errors['Jv_productos_cruzados_m_rad']<1e-12 and errors['Jw_ejes']<1e-12 and errors['determinante']<1e-12
    assert errors['velocidad_lineal_m_s']<1e-8 and errors['potencia_W']<1e-12
    p=parametros();vecs=[np.linspace(lo,hi,nv) for lo,hi,nv in zip(p['qmin'],p['qmax'],[61,61,81])]
    grids=np.meshgrid(*vecs,indexing='ij');Q=np.array([v.ravel() for v in grids]);P=cerrada(Q,p)
    audit=rng.choice(Q.shape[1],600,replace=False);err_grid=0.
    for i in audit:
        err_grid=max(err_grid,float(np.linalg.norm(fk(Q[:,i],p)[:3,3]-P[:,i])))
        assert tiene_inversa(P[:,i],p)
    assert err_grid<1e-12
    q=np.array([20,30,-60])*DEG;ej=metricas(q,p)
    Jv,Jw,_,_=jac(q,p);qd=np.array([5,-3,4])*DEG
    ej['qd_grados_s']=[5,-3,4];ej['v_mm_s']=(1000*Jv@qd).tolist();ej['omega_rad_s']=(Jw@qd).tolist()
    casos=[]
    for codo in [-60,-1,0]:casos.append(metricas(np.array([20,30,codo])*DEG,p))
    q2=np.pi/3;q3=math.acos(-p['a']*math.cos(q2)/p['b'])-q2
    tang=metricas([0,q2,q3],p);casos.append(tang)
    assert casos[0]['rango_posicion']==3 and casos[2]['rango_posicion']==2 and tang['rango_posicion']==2
    assert all(v['rango_completo']==3 for v in casos)
    Js=jac(np.array([20,30,0])*DEG,p)[0];u,_,_=np.linalg.svd(Js)
    vd=.005*u[:,-1];dls=[];lam=.01
    for codo in [-60,-1,0]:
        Jv=jac(np.array([20,30,codo])*DEG,p)[0]
        qpin=np.linalg.pinv(Jv,rcond=1e-12)@vd
        qlam=Jv.T@np.linalg.solve(Jv@Jv.T+lam**2*np.eye(3),vd)
        assert np.linalg.norm(qlam)<=np.linalg.norm(vd)/(2*lam)+1e-12
        dls.append(dict(q3_deg=codo,norma_qd_pinv_rad_s=float(np.linalg.norm(qpin)),
                        norma_qd_dls_rad_s=float(np.linalg.norm(qlam)),
                        error_pinv_mm_s=float(1000*np.linalg.norm(Jv@qpin-vd)),
                        error_dls_mm_s=float(1000*np.linalg.norm(Jv@qlam-vd))))
    bounds=[]
    for es3d in [False,True]:
        for signs in [(1,-1),(1,1)]:bounds.append(limites_analiticos(parametros(*signs,es3d)))
    lim=limites_analiticos(p)
    for qq,zexact in [([0,67.5,22.5],lim['z_max_mm']),([0,-67.5,-22.5],lim['z_min_mm'])]:
        assert abs(fk(np.array(qq)*DEG,p)[2,3]*1000-zexact)<1e-10
    assert abs(math.hypot(*fk([0,q2,q3],p)[:2,3])*1000-lim['r_min_mm'])<1e-10
    qrad=graficas(p,Q,P)
    result=dict(simbolico=sym,posturas_aleatorias=n,escenarios=8,errores_maximos=errors,
                malla=dict(n=[61,61,81],posturas=Q.shape[1],auditoria_fk_ik=600,
                           error_auditoria_m=err_grid,extremos_muestreados_mm=(1000*np.array([P.min(axis=1),P.max(axis=1)]).T).tolist(),
                           puntos_terminales_z_no_negativo=int(np.count_nonzero(P[2]>=0))),
                cotas_analiticas=lim,comparacion_geometrias=bounds,ejemplo=ej,
                casos_singulares=casos,comparacion_dls=dls,
                direccion_velocidad_dls_m_s=vd.tolist(),lambda_m_rad=lam,
                singularidad_radial_barrido_q3_deg=qrad,matlab_ejecutado=False,
                alcance='Modelo propuesto, limites provisionales, colisiones no evaluadas; no validacion experimental.')
    (OUT/'resultados.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    with (OUT/'comparacion_dls.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dls[0]));w.writeheader();w.writerows(dls)
    with (OUT/'cotas_geometricas.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(bounds[0]));w.writeheader();w.writerows(bounds)
    print(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False))


if __name__=='__main__':main()
