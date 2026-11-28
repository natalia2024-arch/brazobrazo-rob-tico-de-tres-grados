"""Paso 6: Lagrange parametrico y ejemplo de barras equivalentes.
Requiere NumPy, SymPy y Matplotlib. No controla hardware.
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
from modelo_cinematico import parametros, fk, jac, DEG

ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'resultados_python';FIG=ROOT/'figuras'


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


def simbolico():
    q2,q3,w1,w2,w3=sp.symbols('q2 q3 w1 w2 w3',real=True)
    A,B,D,H,E,F,J0,P,Q=sp.symbols('A B D H E F J0 P Q',real=True)
    beta=q2+q3;f=J0+H+A*sp.cos(q2)**2+2*B*sp.cos(q2)*sp.cos(beta)+D*sp.cos(beta)**2
    M=sp.Matrix([[f,-E*sp.sin(q2)-F*sp.sin(beta),-F*sp.sin(beta)],
      [-E*sp.sin(q2)-F*sp.sin(beta),A+2*B*sp.cos(q3)+D,B*sp.cos(q3)+D],
      [-F*sp.sin(beta),B*sp.cos(q3)+D,D]])
    w=sp.Matrix([w1,w2,w3]);qs=[sp.Symbol('q1',real=True),q2,q3]
    K=(w.T*M*w)[0]/2;U=P*sp.sin(q2)+Q*sp.sin(beta)
    vel=(M*w).jacobian(qs)*w-sp.Matrix([sp.diff(K,q) for q in qs])
    f2=sp.diff(f,q2);f3=sp.diff(f,q3)
    va=sp.Matrix([f2*w1*w2+f3*w1*w3-E*sp.cos(q2)*w2**2-F*sp.cos(beta)*(w2+w3)**2,
                 -.5*f2*w1**2-B*sp.sin(q3)*(2*w2*w3+w3**2),-.5*f3*w1**2+B*sp.sin(q3)*w2**2])
    assert all(sp.simplify(sp.expand(x))==0 for x in vel-va)
    G=sp.Matrix([0,P*sp.cos(q2)+Q*sp.cos(beta),Q*sp.cos(beta)])
    assert sp.simplify(sp.Matrix([sp.diff(U,q) for q in qs])-G)==sp.zeros(3,1)
    assert sp.simplify(sp.diff(f,q2)-(-A*sp.sin(2*q2)-2*B*sp.sin(2*q2+q3)-D*sp.sin(2*beta)))==0
    return dict(v_lagrange_cerrado=True,gravedad_gradiente_U=True,derivada_f2=True)


def validar_estado(q,qd,qdd,p,d):
    M,C,G,U,der=dinamica(q,qd,p,d);Ma,va,Ga=reducida(q,qd,p,d)
    Mdot=sum(der[:,:,k]*qd[k] for k in range(3));S=Mdot-2*C
    tau=M@qdd+C@qd+G+d['Bv']@qd
    recovered=np.linalg.solve(M,tau-C@qd-G-d['Bv']@qd)
    energy_rate=qd@(M@qdd)+.5*qd@Mdot@qd+G@qd
    return dict(M_cerrada=float(np.linalg.norm(M-Ma)),v_cerrado=float(np.linalg.norm(C@qd-va)),
                G_cerrada=float(np.linalg.norm(G-Ga)),simetria=float(np.linalg.norm(M-M.T)),
                skew=float(np.linalg.norm(S+S.T)),inversa_directa=float(np.linalg.norm(qdd-recovered)),
                balance_potencia=float(abs(tau@qd-qd@d['Bv']@qd-energy_rate))),np.linalg.eigvalsh(M)[0]


def registrar_cad():
    # Se conservan los registros recibidos SIN asignarlos a los cuerpos dinamicos.
    filas=[['A_actualizado_sin_asociacion',None,None,None,455920.15,453238.12,388405.80,-354.57,1672.89,0.],
           ['B_conjunto_CAD_1216_24g',-41.20,35.62,885.37,6805829.,9246747.71,8169411.44,-2945658.86,2542171.53,-2252561.27],
           ['C_componente_seleccionado_previo',-181.97,98.29,826.52,105467.31,199588.20,168051.78,-50950.49,-49798.85,21559.50]]
    with (ROOT/'datos_referencia/registros_CAD_no_asignados.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['id','X_global_mm','Y_global_mm','Z_global_mm',
            'Ixx_gmm2','Iyy_gmm2','Izz_gmm2','Ixy_gmm2','Ixz_gmm2','Iyz_gmm2']);w.writerows(filas)


def figuras(p,cases,t,q):
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10})
    d=parametros_dyn(p,5e-4,.06);_,_,_,geo=masa_gravedad(np.array([25,35,-75])*DEG,p,d,True)
    fig=plt.figure(figsize=(11,4.6),layout='constrained');ax=fig.add_subplot(121,projection='3d')
    S,E,P,C2,C3=[geo[v]*1000 for v in ['S','E','P','C2','C3']]
    ax.plot(*np.array([S,E]).T,color='#175e91',lw=5);ax.plot(*np.array([E,P]).T,color='#2a874a',lw=5)
    for pt,name,color in [(S,'S','#444444'),(E,'E','#444444'),(C2,'C2','#b23222'),(C3,'C3','#b23222'),(P,'PT / mp','#722b91')]:
        ax.scatter(*pt,color=color,s=25)
        offset=np.array([-45,-4,-12]) if name=='PT / mp' else np.array([3,2,4])
        ax.text(*(pt+offset),name,fontsize=9)
    o=geo['O1']*1000;ax.plot([0,0],[0,0],[0,p['h']*1000],color='#777777',lw=3)
    ax.text(-8,-22,50,'J0',fontsize=10);ax.set(xlabel='x [mm]',ylabel='y [mm]',zlabel='',title='a) Cuerpos equivalentes; masas en sus COM')
    ax.text2D(.01,.6,'z [mm]',rotation=90,transform=ax.transAxes);ax.view_init(24,-55);ax.set_box_aspect((1.4,.7,1))
    ax=fig.add_subplot(122)
    eR=np.array([math.cos(25*DEG),math.sin(25*DEG),0])
    for puntos,color in [([S,E],'#175e91'),([E,P],'#2a874a')]:
        pp=np.array(puntos);ax.plot(pp@eR,pp[:,2],color=color,lw=4)
    for pt,name,color in [(S,'S','#444444'),(E,'E','#444444'),(C2,'C2: m2','#b23222'),(C3,'C3: m3','#b23222'),(P,'PT: mp','#722b91')]:
        rr=pt@eR;ax.scatter(rr,pt[2],color=color,s=30);ax.annotate(name,(rr,pt[2]),xytext=(3,9),textcoords='offset points',fontsize=9)
    ax.set(xlabel='Proyección radial [mm]',ylabel='z [mm]',title='b) Proyección en el plano del brazo')
    ax.axis('equal');ax.grid(alpha=.2)
    fig.savefig(FIG/'centros_masa.pdf',bbox_inches='tight');fig.savefig(FIG/'centros_masa.png',dpi=180,bbox_inches='tight');plt.close(fig)
    colors=['#5e6871','#175e91','#d47722'];labels=['0 g','60 g supuestos','80 g supuestos']
    fig,axs=plt.subplots(3,1,figsize=(9.4,7.4),sharex=True,layout='constrained')
    for i,ax in enumerate(axs):
        for c,(row,col) in enumerate(zip(cases,colors)):ax.plot(t,row['tau'][:,i],color=col,label=labels[c])
        ax.set_ylabel(['Base [N m]','Hombro [N m]','Codo [N m]'][i]);ax.grid(alpha=.25)
    axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=3);axs[0].set_title('Torques articulares ideales: barras, J0 = 0.0005 kg m² supuesto',pad=32)
    axs[-1].set_xlabel('Tiempo [s]')
    fig.savefig(FIG/'torques_cargas.pdf',bbox_inches='tight');fig.savefig(FIG/'torques_cargas.png',dpi=180,bbox_inches='tight');plt.close(fig)
    row=cases[1]
    fig,axs=plt.subplots(3,1,figsize=(9.4,7.4),sharex=True,layout='constrained')
    for i,ax in enumerate(axs):
        for key,col,label in [('tauM','#175e91','M qdd'),('tauC','#d47722','v = C qd'),('tauG','#2a874a','G')]:
            ax.plot(t,row[key][:,i],color=col,label=label)
        ax.set_ylabel(['Base [N m]','Hombro [N m]','Codo [N m]'][i]);ax.grid(alpha=.25)
    axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=3);axs[0].set_title('Descomposición del torque; carga puntual supuesta de 60 g',pad=32)
    axs[-1].set_xlabel('Tiempo [s]')
    fig.savefig(FIG/'desglose_torques.pdf',bbox_inches='tight');fig.savefig(FIG/'desglose_torques.png',dpi=180,bbox_inches='tight');plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(9.4,7.4),sharex=True,layout='constrained')
    for row,col,label in zip(cases,colors,labels):
        axs[0].plot(t,row['K'],color=col,label=label)
        axs[1].plot(t,row['U']-row['U'][0],color=col)
        axs[2].plot(t,row['power'],color=col)
    for ax,yl in zip(axs,['K [J]','U - U(0) [J]','Potencia mecánica [W]']):ax.set_ylabel(yl);ax.grid(alpha=.25)
    axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=3);axs[0].set_title('Energía y potencia ideales; no consumo eléctrico medido',pad=32)
    axs[-1].set_xlabel('Tiempo [s]')
    fig.savefig(FIG/'energia_potencia.pdf',bbox_inches='tight');fig.savefig(FIG/'energia_potencia.png',dpi=180,bbox_inches='tight');plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True);FIG.mkdir(exist_ok=True);sim=simbolico();rng=np.random.default_rng(20261128)
    errs={};eigmin=float('inf');n=0;dfd=1e-6;errGfd=0.;errEL=0.;errYaw=0.;errHeight=0.
    for es3d in [False,True]:
        for s38,s32 in [(1,1),(1,-1),(-1,1),(-1,-1)]:
            p=geometria(s38,s32,es3d)
            for j in range(250):
                mp=[0.,.06,.08][j%3];d=parametros_dyn(p,5e-4,mp)
                q=rng.uniform(p['qmin'],p['qmax']);qd=rng.normal(size=3);qdd=rng.normal(size=3)
                e,mine=validar_estado(q,qd,qdd,p,d);eigmin=min(eigmin,float(mine))
                for k,v in e.items():errs[k]=max(errs.get(k,0),v)
                M,C,G,U,der=dinamica(q,qd,p,d);Gfd=[];Kt=[]
                for k in range(3):
                    dq=np.eye(3)[k]*dfd;Mp,_,Up=masa_gravedad(q+dq,p,d);Mm,_,Um=masa_gravedad(q-dq,p,d)
                    Gfd.append((Up-Um)/(2*dfd));Kt.append(.5*qd@(Mp-Mm)@qd/(2*dfd))
                errGfd=max(errGfd,float(np.linalg.norm(G-np.array(Gfd))))
                qp=q+dfd*qd+.5*dfd**2*qdd;qm=q-dfd*qd+.5*dfd**2*qdd
                Mp=masa_gravedad(qp,p,d)[0];Mm=masa_gravedad(qm,p,d)[0]
                tauFD=(Mp@(qd+dfd*qdd)-Mm@(qd-dfd*qdd))/(2*dfd)-Kt+np.array(Gfd)
                errEL=max(errEL,float(np.linalg.norm(tauFD-(M@qdd+C@qd+G))))
                errYaw=max(errYaw,float(np.linalg.norm(der[:,:,0])))
                if j==0:
                    pp=p.copy();pp['h']+=.05;Mh,Gh,_=masa_gravedad(q,pp,d)
                    errHeight=max(errHeight,float(np.linalg.norm(M-Mh)+np.linalg.norm(G-Gh)))
                n+=1
    assert errs['M_cerrada']<1e-12 and errs['v_cerrado']<1e-10 and errs['G_cerrada']<1e-12
    assert errs['skew']<1e-12 and errs['inversa_directa']<1e-9 and eigmin>0
    assert errGfd<1e-7 and errEL<1e-7 and errs['balance_potencia']<1e-12
    # Ensayos del evaluador general con COM y tensores sinteticos no uniformes.
    generic_skew=0.;generic_eig=float('inf')
    for j in range(200):
        p=geometria();d=parametros_dyn(p,7e-4,.04)
        d['r2']=np.array([-.07,.01,-.005]);d['r3']=np.array([.09,.005,.003])
        d['I2']=np.diag([.002,.003,.004]);d['I3']=np.diag([.0002,.0003,.0004])
        q=rng.uniform(p['qmin'],p['qmax']);qd=rng.normal(size=3)
        M,C,G,U,der=dinamica(q,qd,p,d);S=sum(der[:,:,k]*qd[k] for k in range(3))-2*C
        generic_skew=max(generic_skew,float(np.linalg.norm(S+S.T)));generic_eig=min(generic_eig,float(np.linalg.eigvalsh(M)[0]))
    assert generic_skew<1e-12 and generic_eig>0
    refs=np.genfromtxt(ROOT/'datos_referencia/referencias.csv',delimiter=',',names=True)
    t=refs['t_s'];q=np.column_stack([refs[f'q{i}_rad'] for i in [1,2,3]])
    qd=np.column_stack([refs[f'qd{i}_rad_s'] for i in [1,2,3]])
    qdd=np.column_stack([refs[f'qdd{i}_rad_s2'] for i in [1,2,3]])
    p=geometria();cases=[];audit_error=0.;audits=0
    for mp in [0.,.06,.08]:
        d=parametros_dyn(p,5e-4,mp);tauM=[];tauC=[];tauG=[];K=[];Us=[]
        for k,(a,b,c) in enumerate(zip(q,qd,qdd)):
            M,v,G=reducida(a,b,p,d);_,_,U=masa_gravedad(a,p,d)
            tauM.append(M@c);tauC.append(v);tauG.append(G);K.append(.5*b@M@b);Us.append(U)
            if k%50==0:
                Mg,Cg,Gg,_,_=dinamica(a,b,p,d)
                audit_error=max(audit_error,float(np.linalg.norm(M@c+v+G-(Mg@c+Cg@b+Gg))));audits+=1
        row=dict(mp=mp,tauM=np.array(tauM),tauC=np.array(tauC),tauG=np.array(tauG),K=np.array(K),U=np.array(Us))
        row['tau']=row['tauM']+row['tauC']+row['tauG'];row['E']=row['K']+row['U'];row['power']=np.sum(row['tau']*qd,axis=1)
        fields=['t_s']+[f'{prefix}{i}_Nm' for prefix in ['tau','tauM','tauC','tauG'] for i in [1,2,3]]+['K_J','U_J','energia_J','potencia_W']
        matrix=np.column_stack([t,row['tau'],row['tauM'],row['tauC'],row['tauG'],row['K'],row['U'],row['E'],row['power']])
        with (OUT/f'torques_mp{round(mp*1000):03d}.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(fields);w.writerows(matrix)
        cases.append(row)
    assert audit_error<1e-12
    d=parametros_dyn(p,5e-4,.06);M0,C0,G0,U0,_=dinamica(np.array([0,45,-90])*DEG,np.zeros(3),p,d)
    summary=[]
    for row in cases:
        work=float(np.trapezoid(row['power'],t))
        summary.append(dict(mp_kg=row['mp'],picos_tau_Nm=np.max(abs(row['tau']),axis=0).tolist(),
                            max_abs_Mqdd_Nm=np.max(abs(row['tauM']),axis=0).tolist(),
                            max_abs_v_Nm=np.max(abs(row['tauC']),axis=0).tolist(),
                            max_abs_G_Nm=np.max(abs(row['tauG']),axis=0).tolist(),
                            trabajo_neto_J=work,delta_energia_J=float(row['E'][-1]-row['E'][0])))
    registrar_cad();figuras(p,cases,t,q)
    result=dict(simbolico=sim,posturas_aleatorias_barras=n,escenarios_geometricos=8,
       cargas_ensayadas_kg=[0,.06,.08],pruebas_genericas_sinteticas=200,errores_maximos=errs,
       G_gradiente_fd_Nm=errGfd,lagrange_fd_Nm=errEL,M_invariancia_q1=errYaw,M_G_invariancia_altura=errHeight,
       menor_autovalor_M_kgm2=eigmin,general_skew=generic_skew,general_menor_autovalor_M=generic_eig,
       auditorias_torques_curvas=audits,error_auditoria_torque_Nm=audit_error,
       ejemplo=dict(q_deg=[0,45,-90],mp_kg=.06,J0_kgm2=5e-4,M=M0.tolist(),G_Nm=G0.tolist(),U_J=float(U0)),
       trayectoria=dict(duracion_s=float(t[-1]),muestras=len(t),casos=summary),
       semilla=20261128,matlab_ejecutado=False,
       alcance='Dinamica parametrica y barras ilustrativas; parametros inerciales no identificados fisicamente.')
    (ROOT/'verificacion/resultados.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False))


if __name__=='__main__':main()
