"""Paso 5: trayectorias articulares quinticas y referencias cartesianas.
Python 3 + NumPy, SymPy, Matplotlib. No se comunica con hardware.
"""
from pathlib import Path
import csv
import json
import math
import numpy as np
import sympy as sp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from modelo_base import parametros, fk, jac, ik, DEG

ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'resultados_python';FIG=ROOT/'figuras'
SEEDS=np.array([[0,45,-90],[-35,45,-90],[-35,20,-65],[-35,45,-90],
                [35,45,-90],[35,20,-65],[35,45,-90],[0,45,-90]])*DEG
NAMES=['Reposo','Aproximacion origen','Recogida','Elevacion origen',
       'Traslado','Entrega','Retirada','Retorno']
PHASES=[(0,1,0,'Aproximacion origen'),(1,2,0,'Descenso origen'),
        (2,2,1,'Espera cierre'),(2,3,1,'Elevacion origen'),(3,4,1,'Traslado'),
        (4,5,1,'Descenso entrega'),(5,5,0,'Espera apertura'),
        (5,6,0,'Retirada'),(6,7,0,'Retorno')]


def perfil(qi,qf,T,t):
    u=np.clip(np.asarray(t)/T,0,1);d=np.asarray(qf)-qi
    s=10*u**3-15*u**4+6*u**5
    sd=(30*u**2-60*u**3+30*u**4)/T
    sdd=(60*u-180*u**2+120*u**3)/T**2
    sj=(60-360*u+360*u**2)/T**3
    return np.asarray(qi)+np.outer(s,d),np.outer(sd,d),np.outer(sdd,d),np.outer(sj,d)


def duracion(qi,qf,vmax,amax,Ts=.01,Tmin=.5):
    d=np.abs(np.asarray(qf)-qi)
    tv=float(np.max((15/8)*d/vmax));ta=float(np.max(np.sqrt((10/np.sqrt(3))*d/amax)))
    req=max(Tmin,tv,ta);n=max(1,math.ceil(req/Ts-1e-10));T=n*Ts
    vp=(15/8)*d/T;ap=(10/np.sqrt(3))*d/T**2
    assert T>=req-1e-10 and np.all(vp<=vmax*(1+1e-10)) and np.all(ap<=amax*(1+1e-10))
    return T,n,vp,ap


def jdot(q,qd,p):
    Jv,_,_,rho=jac(q,p);v=Jv@qd;q1,q2,q3=q;c,s=math.cos(q1),math.sin(q1)
    b=q2+q3;bd=qd[1]+qd[2];zeta=p['a']*math.sin(q2)+p['b']*math.sin(b)
    rd=-zeta*qd[1]-p['b']*math.sin(b)*qd[2]
    zd=rho*qd[1]+p['b']*math.cos(b)*qd[2]
    D=np.array([[-v[1],s*qd[0]*zeta-c*zd,s*qd[0]*p['b']*math.sin(b)-c*p['b']*math.cos(b)*bd],
                [v[0],-c*qd[0]*zeta-s*zd,-c*qd[0]*p['b']*math.sin(b)-s*p['b']*math.cos(b)*bd],
                [0,rd,-p['b']*math.sin(b)*bd]])
    W=np.array([[0,c*qd[0],c*qd[0]],[0,s*qd[0],s*qd[0]],[0,0,0.]])
    return D,W


def planificar(p,Ts=.01):
    vmax=np.array([15,10,10])*DEG;amax=np.array([30,20,20])*DEG
    targets=np.array([fk(q,p)[:3,3] for q in SEEDS]);rotations=[fk(q,p)[:3,:3] for q in SEEDS]
    Q=[];qref=SEEDS[0];errik=[]
    for pos,R in zip(targets,rotations):
        sols,_=ik(pos,p,qref=qref,Rd=R);assert sols
        qref=sols[0];Q.append(qref);errik.append(np.linalg.norm(fk(qref,p)[:3,3]-pos))
    Q=np.array(Q);arrays=[];fases=[];tick=0
    for k,(i,j,g,nombre) in enumerate(PHASES):
        if i==j:T=1.;n=round(T/Ts);pv=np.zeros(3);pa=pv.copy()
        else:T,n,pv,pa=duracion(Q[i],Q[j],vmax,amax,Ts)
        t=np.arange(n+1)*Ts;q,qd,qdd,jerk=perfil(Q[i],Q[j],T,t)
        fases.append(dict(id=k+1,nombre=nombre,tipo='espera' if i==j else 'movimiento',
                          origen=i,destino=j,inicio_s=tick*Ts,fin_s=(tick+n)*Ts,duracion_s=T,
                          garra_ref=g,pico_vel_deg_s=(pv/DEG).tolist(),pico_acel_deg_s2=(pa/DEG).tolist()))
        # Se elimina el extremo anterior: la union pertenece a la fase siguiente.
        take=slice(None,-1) if k<len(PHASES)-1 else slice(None)
        arrays.append(((tick+np.arange(n+1))[take]*Ts,q[take],qd[take],qdd[take],jerk[take],
                       np.full(len(t[take]),k+1),np.full(len(t[take]),g)))
        tick+=n
    t,q,qd,qdd,jerk,phase,g=[np.concatenate([a[i] for a in arrays]) for i in range(7)]
    pos=[];vel=[];acc=[];omega=[];alpha=[];sigma=[];kappa=[]
    for a,b,c in zip(q,qd,qdd):
        T=fk(a,p);Jv,Jw,_,_=jac(a,p);D,W=jdot(a,b,p);sv=np.linalg.svd(Jv,compute_uv=False)
        pos.append(T[:3,3]);vel.append(Jv@b);acc.append(Jv@c+D@b)
        omega.append(Jw@b);alpha.append(Jw@c+W@b);sigma.append(sv[-1]);kappa.append(sv[0]/sv[-1])
    tr=dict(t=t,q=q,qd=qd,qdd=qdd,jerk=jerk,phase=phase,g=g,pos=np.array(pos),
            vel=np.array(vel),acc=np.array(acc),omega=np.array(omega),alpha=np.array(alpha),
            sigma=np.array(sigma),kappa=np.array(kappa),beta=q[:,1]+q[:,2],Q=Q,P=targets,
            fases=fases,vmax=vmax,amax=amax,Ts=Ts,error_ik=float(max(errik)))
    tr['eventos']=[dict(t_s=0.,accion='solicitar_apertura',garra_ref=0),
                   dict(t_s=fases[2]['inicio_s'],accion='solicitar_cierre',garra_ref=1),
                   dict(t_s=fases[6]['inicio_s'],accion='solicitar_apertura',garra_ref=0)]
    assert len(t)==3828 and abs(t[-1]-38.27)<1e-10
    assert np.all(q>=p['qmin']-1e-9) and np.all(q<=p['qmax']+1e-9)
    assert np.all(np.max(np.abs(qd),axis=0)<=vmax*(1+1e-9))
    assert np.all(np.max(np.abs(qdd),axis=0)<=amax*(1+1e-9))
    assert np.max(np.abs(tr['beta']+np.pi/4))<1e-8
    assert np.min(tr['sigma'])>1e-12 and np.min(tr['pos'][:,2])>0
    assert np.max(np.abs(np.diff(t)-Ts))<1e-10
    for f in fases:
        a,b,c,_=perfil(Q[f['origen']],Q[f['destino']],f['duracion_s'],[0,f['duracion_s']])
        assert np.linalg.norm(a[0]-Q[f['origen']])<1e-12 and np.linalg.norm(a[1]-Q[f['destino']])<1e-12
        assert np.max(np.abs(b))<1e-12 and np.max(np.abs(c))<1e-12
    for e in tr['eventos']:
        idx=np.argmin(abs(t-e['t_s']));assert abs(t[idx]-e['t_s'])<1e-10
        assert g[idx]==e['garra_ref'] and np.linalg.norm(qd[idx])<1e-10 and np.linalg.norm(qdd[idx])<1e-10
    assert np.linalg.norm(q[0]-q[-1])<1e-10 and g[0]==g[-1]==0
    return tr


def simbolico():
    u=sp.symbols('u',real=True);s=10*u**3-15*u**4+6*u**5
    sd=sp.diff(s,u);sdd=sp.diff(sd,u)
    assert s.subs(u,0)==0 and s.subs(u,1)==1
    assert all(expr.subs(u,v)==0 for expr in [sd,sdd] for v in [0,1])
    assert sd.subs(u,sp.Rational(1,2))==sp.Rational(15,8)
    uc=(3-sp.sqrt(3))/6;assert sp.simplify(sdd.subs(u,uc)-10/sp.sqrt(3))==0
    return dict(extremos_quintico=True,maximo_velocidad_15_8=True,maximo_aceleracion_10_raiz3=True)


def exportar(tr):
    cols=['t_s','q1_rad','q2_rad','q3_rad','qd1_rad_s','qd2_rad_s','qd3_rad_s',
          'qdd1_rad_s2','qdd2_rad_s2','qdd3_rad_s2','x_m','y_m','z_m','vx_m_s','vy_m_s','vz_m_s',
          'ax_m_s2','ay_m_s2','az_m_s2','beta_rad','sigma_min_m_rad','kappa','garra_ref','fase_id']
    M=np.column_stack([tr['t'],tr['q'],tr['qd'],tr['qdd'],tr['pos'],tr['vel'],tr['acc'],
                       tr['beta'],tr['sigma'],tr['kappa'],tr['g'],tr['phase']])
    with (OUT/'referencias.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(cols);w.writerows(M)
    with (OUT/'puntos.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['id','nombre','q1_deg','q2_deg','q3_deg','x_mm','y_mm','z_mm'])
        for i in range(8):w.writerow([i,NAMES[i],*(tr['Q'][i]/DEG),*(tr['P'][i]*1000)])
    fields=['id','nombre','tipo','inicio_s','fin_s','duracion_s','garra_ref','origen','destino']
    with (OUT/'fases.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(tr['fases'])
    with (OUT/'eventos.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['t_s','accion','garra_ref']);w.writeheader();w.writerows(tr['eventos'])


def graficas(tr):
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10})
    colors=['#175e91','#db781c','#2a874a'];t=tr['t']
    fig=plt.figure(figsize=(10.7,4.7),layout='constrained')
    ax=fig.add_subplot(121,projection='3d');P=tr['pos']*1000
    ax.plot(*P.T,color=colors[0],lw=2);ax.set(xlabel='x [mm]',ylabel='y [mm]',zlabel='',title='a) Recorrido del punto terminal')
    ax.text2D(.01,.60,'z [mm]',rotation=90,transform=ax.transAxes)
    ax.set_box_aspect((1,1.6,.7));ax.view_init(23,36)
    ids=[0,1,2,4,5];texts=['P0/P7','P1/P3','P2','P4/P6','P5']
    for i,txt in zip(ids,texts):
        xyz=tr['P'][i]*1000;ax.scatter(*xyz,color='#a42722',s=23)
        ax.text(xyz[0]+2,xyz[1]+4,xyz[2]+3,txt,fontsize=8)
    ax=fig.add_subplot(122);ax.plot(P[:,0],P[:,1],color=colors[0],lw=1.7)
    for i,txt in zip(ids,texts):
        xy=tr['P'][i,:2]*1000;ax.scatter(*xy,color='#a42722',s=20)
        offset={0:(8,6),1:(-48,6),2:(8,6),4:(-44,-12),5:(8,7)}[i]
        ax.annotate(txt,xy,xytext=offset,textcoords='offset points',fontsize=9)
    ax.set(xlabel='x [mm]',ylabel='y [mm]',title='b) Vista superior; ida y vuelta se superponen')
    ax.axis('equal');ax.grid(alpha=.25)
    fig.savefig(FIG/'recorrido.pdf',bbox_inches='tight');fig.savefig(FIG/'recorrido.png',dpi=180,bbox_inches='tight');plt.close(fig)
    def sombrear(ax):
        for f in tr['fases']:
            if f['tipo']=='espera':ax.axvspan(f['inicio_s'],f['fin_s'],color='#9c9c9c',alpha=.18)
        for f in tr['fases'][:-1]:ax.axvline(f['fin_s'],color='#52616b',lw=.6,ls=':',alpha=.6)
        ax.grid(alpha=.2);ax.set_xlim(t[0],t[-1])
    fig,axs=plt.subplots(3,1,figsize=(9.5,7.6),sharex=True,layout='constrained')
    for ax,vals,label in zip(axs,[tr['q']/DEG,tr['qd']/DEG,tr['qdd']/DEG],
                              ['q [grados]','qd [grados/s]','qdd [grados/s²]']):
        for i,col in enumerate(colors):ax.plot(t,vals[:,i],color=col,label=['Base','Hombro','Codo'][i])
        ax.set_ylabel(label);sombrear(ax)
    axs[0].set_title('Referencias articulares; pausas sombreadas');axs[0].legend(loc='upper right',ncol=3)
    axs[-1].set_xlabel('Tiempo [s]')
    fig.savefig(FIG/'perfiles_articulares.pdf',bbox_inches='tight');fig.savefig(FIG/'perfiles_articulares.png',dpi=180,bbox_inches='tight');plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(9.5,7.6),sharex=True,layout='constrained')
    for ax,vals,label in zip(axs,[tr['pos']*1000,tr['vel']*1000,tr['acc']*1000],
                              ['Posición [mm]','Velocidad [mm/s]','Aceleración [mm/s²]']):
        for i,col in enumerate(colors):ax.plot(t,vals[:,i],color=col,label=['x','y','z'][i])
        ax.set_ylabel(label);sombrear(ax)
    axs[0].set_title('Referencias cartesianas calculadas con el modelo');axs[0].legend(loc='upper right',ncol=3)
    axs[-1].set_xlabel('Tiempo [s]')
    fig.savefig(FIG/'perfiles_cartesianos.pdf',bbox_inches='tight');fig.savefig(FIG/'perfiles_cartesianos.png',dpi=180,bbox_inches='tight');plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(9.5,7.4),sharex=True,layout='constrained')
    axs[0].step(t,tr['g'],where='post',color=colors[0],lw=1.8);axs[0].set(ylim=(-.15,1.2),yticks=[0,1],ylabel='Garra ref.')
    axs[0].set_title('0: solicitar apertura; 1: solicitar cierre (sin detección de agarre)')
    for e in tr['eventos'][1:]:
        axs[0].axvline(e['t_s'],ls='--',color=colors[1],lw=1)
        axs[0].text(e['t_s']+.3,.55,f"{e['t_s']:.2f} s",color=colors[1],fontsize=9)
    axs[1].plot(t,tr['beta']/DEG,color=colors[0]);axs[1].set(ylim=(-46,-44),ylabel='q2 + q3 [grados]')
    axs[2].plot(t,1000*tr['sigma'],color=colors[0]);axs[2].set_ylabel('sigma min [mm/rad]',color=colors[0])
    twin=axs[2].twinx();twin.plot(t,tr['kappa'],color=colors[1],ls='--');twin.set_ylabel('Condición κ',color=colors[1])
    for ax in axs:sombrear(ax)
    axs[-1].set_xlabel('Tiempo [s]')
    fig.savefig(FIG/'secuencia_regularidad.pdf',bbox_inches='tight');fig.savefig(FIG/'secuencia_regularidad.png',dpi=180,bbox_inches='tight');plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True);FIG.mkdir(exist_ok=True)
    sym=simbolico();rng=np.random.default_rng(20261128)
    err=dict(Jvd_FD_m_rad_s=0.,Jwd_FD=0.,acel_derivada_v_m_s2=0.,acel_FK_m_s2=0.)
    count=0;accFK=0;dt=1e-6;h2=1e-4
    planes=[];nominal=None
    for es3d in [False,True]:
        for s38,s32 in [(1,1),(1,-1),(-1,1),(-1,-1)]:
            p=parametros(s38,s32,es3d);tr=planificar(p)
            planes.append(dict(s38=s38,s32=s32,a2_mm=p['a']*1000,d_mm=p['d']*1000,
                  duracion_s=float(tr['t'][-1]),muestras=len(tr['t']),sigma_min_m_rad=float(min(tr['sigma'])),
                  altura_min_mm=float(min(tr['pos'][:,2])*1000),error_ik_m=tr['error_ik']))
            if s38==1 and s32==-1 and not es3d:nominal=tr
            for k in range(250):
                q=rng.uniform(p['qmin'],p['qmax']);qd=rng.normal(size=3);qdd=rng.normal(size=3)
                D,W=jdot(q,qd,p);Jp,Wp,_,_=jac(q+dt*qd,p);Jm,Wm,_,_=jac(q-dt*qd,p)
                err['Jvd_FD_m_rad_s']=max(err['Jvd_FD_m_rad_s'],float(np.linalg.norm(D-(Jp-Jm)/(2*dt))))
                err['Jwd_FD']=max(err['Jwd_FD'],float(np.linalg.norm(W-(Wp-Wm)/(2*dt))))
                Jv=jac(q,p)[0];acc=Jv@qdd+D@qd
                qp=q+dt*qd+.5*dt**2*qdd;qm=q-dt*qd+.5*dt**2*qdd
                afd=(jac(qp,p)[0]@(qd+dt*qdd)-jac(qm,p)[0]@(qd-dt*qdd))/(2*dt)
                err['acel_derivada_v_m_s2']=max(err['acel_derivada_v_m_s2'],float(np.linalg.norm(afd-acc)))
                if k<50:
                    qp=q+h2*qd+.5*h2**2*qdd;qm=q-h2*qd+.5*h2**2*qdd
                    a2=(fk(qp,p)[:3,3]-2*fk(q,p)[:3,3]+fk(qm,p)[:3,3])/h2**2
                    err['acel_FK_m_s2']=max(err['acel_FK_m_s2'],float(np.linalg.norm(a2-acc)));accFK+=1
                count+=1
    assert max(err[k] for k in list(err)[:3])<1e-8 and err['acel_FK_m_s2']<1e-5
    tr=nominal;exportar(tr);graficas(tr)
    result=dict(simbolico=sym,escenarios_trayectoria=planes,muestras_verificadas_8_planes=sum(v['muestras'] for v in planes),
      posturas_aleatorias_Jdot=count,comprobaciones_aceleracion_FK=accFK,errores_maximos=err,
      plan_principal=dict(duracion_s=float(tr['t'][-1]),muestras=len(tr['t']),Ts_s=tr['Ts'],
        pico_qd_deg_s=(np.max(abs(tr['qd']),axis=0)/DEG).tolist(),
        pico_qdd_deg_s2=(np.max(abs(tr['qdd']),axis=0)/DEG).tolist(),
        altura_min_mm=float(min(tr['pos'][:,2])*1000),altura_max_mm=float(max(tr['pos'][:,2])*1000),
        rho_min_mm=float((parametros()['a']*math.cos(45*DEG)+parametros()['b']*math.cos(45*DEG))*1000),
        sigma_min_mm_rad=float(min(tr['sigma'])*1000),condicion_max=float(max(tr['kappa'])),
        error_beta_deg=float(max(abs(tr['beta']+np.pi/4))/DEG),
        pico_vel_cart_mm_s=float(max(np.linalg.norm(tr['vel'],axis=1))*1000),
        pico_acel_cart_mm_s2=float(max(np.linalg.norm(tr['acc'],axis=1))*1000),
        cierre_ciclo_rad=float(np.linalg.norm(tr['q'][0]-tr['q'][-1])),error_ik_m=tr['error_ik'],
        fases=tr['fases'],eventos=tr['eventos']),
      semilla=20261128,matlab_ejecutado=False,
      alcance='Referencias ilustrativas del modelo; sin seguimiento simulado, sin prueba fisica ni comprobacion de colisiones.')
    (ROOT/'verificacion/resultados.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False))


if __name__=='__main__':main()
