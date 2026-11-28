"""LQR/LQG continuo y discreto: barras 3R ilustrativas, sin hardware."""
from pathlib import Path
import json
import numpy as np
from scipy.linalg import solve_continuous_are,solve_discrete_are,expm,block_diag
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from modelo_paso6 import geometria,parametros_dyn,reducida

ROOT=Path(__file__).resolve().parents[1];TS=.01;QB=np.deg2rad([0.,45.,-90.]);LIMIT=np.array([.3,3.,.6])

def linealizar(idx=(0,1,2)):
 p=geometria();d=parametros_dyn(p,5e-4,.06);n=len(idx);idx=list(idx)
 M,_,G=reducida(QB,np.zeros(3),p,d);H=np.zeros((3,3));h=1e-20
 for k in range(3):
  qc=QB.astype(complex);qc[k]+=1j*h;H[:,k]=reducida(qc,np.zeros(3),p,d)[2].imag/h
 Mr=M[np.ix_(idx,idx)];Hr=H[np.ix_(idx,idx)]
 A=np.block([[np.zeros((n,n)),np.eye(n)],[-np.linalg.solve(Mr,Hr),np.zeros((n,n))]])
 B=np.vstack([np.zeros((n,n)),np.linalg.solve(Mr,np.eye(n))]);C=np.hstack([np.eye(n),np.zeros((n,n))])
 return dict(A=A,B=B,C=C,D=np.zeros((n,n)),M=Mr,H=Hr,G=G[idx],idx=idx,n=n)

def disenar(m):
 A,B,C=m['A'],m['B'],m['C'];n=m['n'];nx=2*n;I=np.eye(nx)
 Q=np.diag(np.r_[np.full(n,1/np.deg2rad(5)**2),np.full(n,1/np.deg2rad(30)**2)])
 umax=np.array([.15,.50,.15])[m['idx']];R=np.diag(1/umax**2)
 W=np.diag(np.array([.005,.020,.005])[m['idx']]**2)
 Rv=np.eye(n)*np.deg2rad(.10)**2;Vc=TS*Rv;Wxx=B@W@B.T
 P=solve_continuous_are(A,B,Q,R);F=np.linalg.solve(R,B.T@P)
 Pe=solve_continuous_are(A.T,C.T,Wxx,Vc);L=np.linalg.solve(Vc,C@Pe).T
 N=-np.linalg.inv(C@np.linalg.solve(A-B@F,B))
 E=expm(np.block([[A,B],[np.zeros((n,nx+n))]])*TS);Ad=E[:nx,:nx];Bd=E[:nx,nx:]
 V=expm(np.block([[A,Wxx],[np.zeros((nx,nx)),-A.T]])*TS)
 Qw=V[:nx,nx:]@Ad.T;Qw=(Qw+Qw.T)/2
 Pd=solve_discrete_are(Ad,Bd,TS*Q,TS*R);Fd=np.linalg.solve(TS*R+Bd.T@Pd@Bd,Bd.T@Pd@Ad)
 Ped=solve_discrete_are(Ad.T,C.T,Qw,Rv);Ld=np.linalg.solve(C@Ped@C.T+Rv,C@Ped@Ad.T).T
 Nd=np.linalg.inv(C@np.linalg.solve(I-Ad+Bd@Fd,Bd))
 m.update(Q=Q,R=R,W=W,Vc=Vc,Rv=Rv,P=P,F=F,Pe=Pe,L=L,N=N,Ad=Ad,Bd=Bd,Qw=Qw,Pd=Pd,Fd=Fd,Ped=Ped,Ld=Ld,Nd=Nd)
 return m

def verificar(m):
 A,B,C,Q,R,F,P,L,Pe=m['A'],m['B'],m['C'],m['Q'],m['R'],m['F'],m['P'],m['L'],m['Pe'];n=m['n'];nx=2*n
 Ad,Bd,Fd,Ld=m['Ad'],m['Bd'],m['Fd'],m['Ld']
 ctr=np.hstack([np.linalg.matrix_power(A,k)@B for k in range(nx)])
 obs=np.vstack([C@np.linalg.matrix_power(A,k) for k in range(nx)])
 aug=np.block([[A,-B@F],[L@C,A-B@F-L@C]])
 augd=np.block([[Ad,-Bd@Fd],[Ld@C,Ad-Bd@Fd-Ld@C]])
 resP=A.T@P+P@A-P@B@np.linalg.solve(R,B.T@P)+Q
 resE=A@Pe+Pe@A.T-Pe@C.T@np.linalg.solve(m['Vc'],C@Pe)+B@m['W']@B.T
 resD=Ad.T@m['Pd']@Ad-m['Pd']-Ad.T@m['Pd']@Bd@np.linalg.solve(TS*R+Bd.T@m['Pd']@Bd,Bd.T@m['Pd']@Ad)+TS*Q
 resEd=Ad@m['Ped']@Ad.T-m['Ped']-Ld@(C@m['Ped']@C.T+m['Rv'])@Ld.T+m['Qw']
 assert np.linalg.matrix_rank(ctr)==nx and np.linalg.matrix_rank(obs)==nx
 assert max(np.linalg.eigvals(aug).real)<0 and max(abs(np.linalg.eigvals(augd)))<1
 assert np.linalg.norm(resP)/np.linalg.norm(Q)<1e-8 and np.linalg.norm(resE)<1e-8
 assert np.linalg.norm(resD)/np.linalg.norm(TS*Q)<1e-8 and np.linalg.norm(resEd)<1e-8
 return dict(controlable=int(np.linalg.matrix_rank(ctr)),observable=int(np.linalg.matrix_rank(obs)),
  residuo_CARE_relativo=float(np.linalg.norm(resP)/np.linalg.norm(Q)),residuo_Kalman_CARE=float(np.linalg.norm(resE)),
  residuo_DARE_relativo=float(np.linalg.norm(resD)/np.linalg.norm(TS*Q)),residuo_Kalman_DARE=float(np.linalg.norm(resEd)),
  max_real_polos_LQR=float(max(np.linalg.eigvals(A-B@F).real)),max_real_polos_observador=float(max(np.linalg.eigvals(A-L@C).real)),
  radio_LQG_discreto=float(max(abs(np.linalg.eigvals(augd)))),
  error_prefiltro=float(np.linalg.norm(-C@np.linalg.solve(A-B@F,B)@m['N']-np.eye(n))),
  error_prefiltro_d=float(np.linalg.norm(C@np.linalg.solve(np.eye(nx)-Ad+Bd@Fd,Bd)@m['Nd']-np.eye(n))))

def planta(x,u,p,d):
 M,v,G=reducida(x[:3],x[3:],p,d);return np.r_[x[3:],np.linalg.solve(M,u-v-G)]

def rk4(x,u,p,d,nsub=2):
 h=TS/nsub
 for _ in range(nsub):
  a=planta(x,u,p,d);b=planta(x+h*a/2,u,p,d);c=planta(x+h*b/2,u,p,d);e=planta(x+h*c,u,p,d)
  x=x+h*(a+2*b+2*c+e)/6
 return x

def simular(m,t,qr,kind='LQG',linear=False,noise=False,pert=True,mp=.06,eta=None,nsub=2,qdref_all=None):
 p=geometria();d=parametros_dyn(p,5e-4,mp);nom=parametros_dyn(p,5e-4,.06)
 x=np.r_[QB,np.zeros(3)];x[:3]+=np.deg2rad([3,-3,2]) if pert else 0
 xb=np.r_[QB,np.zeros(3)];xh=np.zeros(6);integ=np.zeros(3);vf=np.zeros(3);yprev=x[:3].copy()
 mi=np.diag(reducida(QB,np.zeros(3),p,nom)[0]);kp=96*mi;ki=128*mi;kd=18*mi;alpha=np.exp(-TS/.03)
 if qdref_all is None:qdref_all=np.zeros_like(qr) if pert else np.gradient(qr,TS,axis=0)
 lines=[];status='completa'
 for k,tk in enumerate(t):
  y=x[:3]+(eta[k,:3] if noise else 0);dr=qr[k]-QB
  if kind=='LQR':raw=m['G']-m['Fd']@(x-xb)+m['Nd']@dr
  elif kind=='LQG':raw=m['G']-m['Fd']@xh+m['Nd']@dr
  else:
   err=qr[k]-y;vf=alpha*vf+(1-alpha)*(y-yprev)/TS
   qdr=qdref_all[k]
   raw=kp*err+ki*integ+kd*(qdr-vf)+reducida(y,np.zeros(3),p,nom)[2]
  u=np.clip(raw,-LIMIT,LIMIT);sat=abs(u-raw)>1e-12
  estimate=x if kind=='LQR' else xb+xh if kind=='LQG' else np.r_[y,vf]
  lines.append(np.r_[tk,x,estimate,qr[k],qr[k]-x[:3],u,sat.astype(float),y])
  if k==len(t)-1:break
  xhn=m['Ad']@xh+m['Bd']@(u-m['G'])+m['Ld']@(y-QB-m['C']@xh)
  if kind=='PID':integ+=TS*(err+(u-raw)/(ki*.2));yprev=y.copy()
  if linear:x=xb+m['Ad']@(x-xb)+m['Bd']@(u-m['G'])
  else:x=rk4(x,u,p,d,nsub)
  if noise:x+=eta[k,3:]
  xh=xhn
  if np.any(x[:3]<p['qmin']) or np.any(x[:3]>p['qmax']) or not np.all(np.isfinite(x)):
   status='fuera_de_limites';break
 a=np.array(lines);err=a[:,16:19];est=a[:,7:13]-a[:,1:7]
 met=dict(estado=status,duracion_s=float(a[-1,0]),muestras=len(a),rmse_deg=np.rad2deg(np.sqrt(np.mean(err**2,axis=0))).tolist(),
  max_error_deg=np.rad2deg(np.max(abs(err),axis=0)).tolist(),final_error_deg=np.rad2deg(err[-1]).tolist(),
  pico_torque_Nm=np.max(abs(a[:,19:22]),axis=0).tolist(),saturacion_pct=(100*np.mean(a[:,22:25],axis=0)).tolist(),
  rmse_estimacion_vel_deg_s=np.rad2deg(np.sqrt(np.mean(est[:,3:]**2,axis=0))).tolist())
 return a,met

def frecuencia(m,discrete=False):
 A,B,C,F,L=m['A'],m['B'],m['C'],m['F'],m['L'];nx=A.shape[0];n=m['n']
 if discrete:A,B,F,L=m['Ad'],m['Bd'],m['Fd'],m['Ld']
 Ac=A-B@F-L@C;w=np.logspace(-2,np.log10(.99*np.pi/TS) if discrete else 3,1800)
 curves=[];err=0
 for om in w:
  ss=np.exp(1j*om*TS) if discrete else 1j*om
  G=C@np.linalg.solve(ss*np.eye(nx)-A,B);K=F@np.linalg.solve(ss*np.eye(nx)-Ac,L)
  loop=G@K;S=np.linalg.solve(np.eye(n)+loop,np.eye(n));T=loop@S
  err=max(err,float(np.linalg.norm(S+T-np.eye(n))))
  curves.append(np.r_[om,np.linalg.svd(loop,compute_uv=False),np.linalg.svd(S,compute_uv=False),np.linalg.svd(T,compute_uv=False)])
 a=np.array(curves);Ms=a[:,1+n].max();Mt=a[:,1+2*n].max()
 return a,dict(Ms=float(Ms),Ms_dB=float(20*np.log10(Ms)),omega_Ms=float(w[np.argmax(a[:,1+n])]),
  Mt=float(Mt),Mt_dB=float(20*np.log10(Mt)),omega_Mt=float(w[np.argmax(a[:,1+2*n])]),error_S_mas_T=float(err))

def dibujos(runs,refs,fc,fd):
 f=ROOT/'figuras';plt.rcParams.update({'font.size':10});colors={'PID':'#b17a21','LQR':'#39814c','LQG':'#1569a1'}
 for group,title in [('reg','Regulación no lineal: perturbación inicial'),('tray','Referencia original: prueba fuera del entorno local')]:
  fig,axs=plt.subplots(3,1,figsize=(8.8,7),sharex=True,layout='constrained')
  for i,ax in enumerate(axs):
   z=runs[group+'_LQG'];ax.plot(z[:,0],np.rad2deg(z[:,13+i]),'k--',label='Referencia')
   for key in ['PID','LQR','LQG']:
    z=runs[group+'_'+key];ax.plot(z[:,0],np.rad2deg(z[:,1+i]),color=colors[key],label=key)
   ax.set_ylabel(['Base [grados]','Hombro [grados]','Codo [grados]'][i]);ax.grid(alpha=.2)
  axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=4);axs[0].set_title(title,pad=30);axs[-1].set_xlabel('Tiempo [s]')
  fig.savefig(f/f'{group}.pdf');fig.savefig(f/f'{group}.png',dpi=150);plt.close(fig)
 fig,axs=plt.subplots(3,1,figsize=(8.8,7),sharex=True,layout='constrained');z=runs['ruido_LQG']
 for i,ax in enumerate(axs):
  ax.plot(z[:,0],np.rad2deg(z[:,4+i]),label='Velocidad real',color='#555555');ax.plot(z[:,0],np.rad2deg(z[:,10+i]),label='Kalman predictor',color='#1569a1')
  ax.set_ylabel(f'Velocidad {i+1} [grados/s]');ax.grid(alpha=.2)
 axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=2);axs[0].set_title('Estimación de velocidades; ruido gaussiano supuesto',pad=30);axs[-1].set_xlabel('Tiempo [s]')
 fig.savefig(f/'kalman.pdf');fig.savefig(f/'kalman.png',dpi=150);plt.close(fig)
 for tag,curve in [('continuo',fc),('discreto',fd)]:
  fig,axs=plt.subplots(3,1,figsize=(8.8,7),sharex=True,layout='constrained')
  for j,ax in enumerate(axs):
   for i in range(3):ax.semilogx(curve[:,0],20*np.log10(np.maximum(curve[:,1+3*j+i],1e-15)),label=f'sigma {i+1}')
   ax.axhline(0,color='#777',ls=':',lw=.8);ax.set_ylabel('Magnitud [dB]');ax.set_title(['Lazo abierto Gn K','Sensibilidad S','Complementaria T'][j]);ax.grid(alpha=.2)
  axs[0].legend(loc='best',ncol=3);axs[-1].set_xlabel('Frecuencia [rad/s]');
  fig.savefig(f/f'frecuencia_{tag}.pdf');fig.savefig(f/f'frecuencia_{tag}.png',dpi=150);plt.close(fig)

def serial(m):
 return {k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in m.items()}

def numeros_tex(m,m2):
 def num(v):return '0' if abs(v)<1e-9 else f'{v:.5f}'.rstrip('0').rstrip('.')
 def matrix(x):
  a=np.asarray(x);a=a[:,None] if a.ndim==1 else a
  return r'\begin{bmatrix}'+'\\\\'.join('&'.join(num(v) for v in row) for row in a)+r'\end{bmatrix}'
 lines=[]
 for k in ['A','B','G','F','L','Fd','Ld','N','Nd']:
  lines.append(r'\newcommand{\Matriz'+k+'}{'+matrix(m[k])+'}')
 for k in ['A','B','F','L']:
  lines.append(r'\newcommand{\Matriz'+k+'dos}{'+matrix(m2[k])+'}')
 salida = ROOT / 'secciones' / 'numeros.tex'
 salida.parent.mkdir(exist_ok=True)
 salida.write_text('\n'.join(lines) + '\n', encoding='utf-8')

def comprobar_covarianza(m):
 rng=np.random.default_rng(7731);e=np.zeros(6);rows=[]
 val,vec=np.linalg.eigh(m['Qw']);root=vec@np.diag(np.sqrt(np.maximum(val,0)))
 Ae=m['Ad']-m['Ld']@m['C']
 for i in range(40000):
  e=Ae@e+root@rng.standard_normal(6)-m['Ld']@(np.deg2rad(.10)*rng.standard_normal(3))
  if i>=10000:rows.append(e.copy())
 cov=np.cov(np.array(rows),rowvar=False,bias=True)
 err=float(np.linalg.norm(cov-m['Ped'])/np.linalg.norm(m['Ped']));assert err<.10
 return err

def main():
 for n in ['figuras','resultados_python']:(ROOT/n).mkdir(exist_ok=True)
 m=disenar(linealizar());m2=disenar(linealizar((0,1)));checks=verificar(m);checks2=verificar(m2)
 # Jacobianos independientes de la planta por diferencias centrales.
 p=geometria();d=parametros_dyn(p,5e-4,.06);x0=np.r_[QB,np.zeros(3)];eps=1e-6
 Af=np.column_stack([(planta(x0+np.eye(6)[i]*eps,m['G'],p,d)-planta(x0-np.eye(6)[i]*eps,m['G'],p,d))/(2*eps) for i in range(6)])
 Bf=np.column_stack([(planta(x0,m['G']+np.eye(3)[i]*eps,p,d)-planta(x0,m['G']-np.eye(3)[i]*eps,p,d))/(2*eps) for i in range(3)])
 checks['error_A_fd']=float(np.linalg.norm(Af-m['A']));checks['error_B_fd']=float(np.linalg.norm(Bf-m['B']));assert checks['error_A_fd']<1e-6 and checks['error_B_fd']<1e-6
 refs=np.genfromtxt(ROOT/'datos_referencia/referencias.csv',delimiter=',',names=True);t=refs['t_s'];qr=np.column_stack([refs[f'q{i}_rad'] for i in [1,2,3]])
 vr=np.column_stack([refs[f'qd{i}_rad_s'] for i in [1,2,3]])
 rng=np.random.default_rng(20261128);ew,ev=np.linalg.eigh(m['Qw']);root=ev@np.diag(np.sqrt(np.maximum(ew,0)))
 eta=np.column_stack([rng.standard_normal((len(t),3))*np.deg2rad(.10),rng.standard_normal((len(t),6))@root.T])
 np.savetxt(ROOT/'datos_referencia/ruidos.csv',np.column_stack([t,eta]),delimiter=',',header='t_s,n1_rad,n2_rad,n3_rad,wq1,wq2,wq3,wv1,wv2,wv3',comments='')
 runs={};metrics={};tr=np.arange(801)*TS;qr0=np.tile(QB,(len(tr),1))
 for key in ['PID','LQR','LQG']:
  for group,noisy in [('reg',False),('ruido',True)]:
   a,v=simular(m,tr,qr0,key,noise=noisy,eta=eta);runs[group+'_'+key]=a;metrics[group+'_'+key]=v
  a,v=simular(m,t,qr,key,pert=False,eta=eta,qdref_all=vr);runs['tray_'+key]=a;metrics['tray_'+key]=v
 for key in ['LQR','LQG']:
  a,v=simular(m,tr,qr0,key,linear=True,eta=eta);runs['lineal_'+key]=a;metrics['lineal_'+key]=v
 a,v=simular(m,t,qr,'LQG',pert=False,mp=.08,eta=eta,qdref_all=vr);runs['tray_LQG_80g']=a;metrics['tray_LQG_80g']=v
 for k,a in runs.items():np.savetxt(ROOT/'resultados_python'/f'{k}.csv',a,delimiter=',',header='t_s,q1,q2,q3,v1,v2,v3,qh1,qh2,qh3,vh1,vh2,vh3,qr1,qr2,qr3,e1,e2,e3,tau1,tau2,tau3,sat1,sat2,sat3,y1,y2,y3',comments='')
 assert all(v['estado']=='completa' for v in metrics.values())
 fc,pc=frecuencia(m);fd,pd=frecuencia(m,True);assert pc['error_S_mas_T']<1e-8 and pd['error_S_mas_T']<1e-8
 np.savetxt(ROOT/'resultados_python/frecuencia_continua.csv',fc,delimiter=',',header='omega,loop1,loop2,loop3,S1,S2,S3,T1,T2,T3',comments='')
 np.savetxt(ROOT/'resultados_python/frecuencia_discreta.csv',fd,delimiter=',',header='omega,loop1,loop2,loop3,S1,S2,S3,T1,T2,T3',comments='')
 drawings=dibujos(runs,refs,fc,fd)
 fine,_=simular(m,tr,qr0,'LQG',eta=eta,nsub=4);checks['refinamiento_RK4']=float(np.max(abs(fine[:,1:7]-runs['reg_LQG'][:,1:7])))
 assert checks['refinamiento_RK4']<1e-5
 checks['error_covarianza_MonteCarlo_relativo']=comprobar_covarianza(m)
 for key in ['lineal_LQR','lineal_LQG','reg_PID','reg_LQR','reg_LQG']:
  arr=runs[key];dx=arr[:,1:7]-np.r_[QB,np.zeros(3)];du=arr[:,19:22]-m['G']
  metrics[key]['costo_cuadratico_horizonte_finito']=float(TS*np.sum(np.einsum('ki,ij,kj->k',dx,m['Q'],dx)+np.einsum('ki,ij,kj->k',du,m['R'],du)))
 numeros_tex(m,m2)
 result=dict(modelo3=serial(m),modelo2=serial(m2),verificaciones3=checks,verificaciones2=checks2,
  frecuencia_continua=pc,frecuencia_discreta=pd,metricas=metrics,Ts=TS,semilla=20261128,matlab_ejecutado=False,
  alcance='Barras ilustrativas; no parametros ni ruido identificados fisicamente.')
 (ROOT/'verificacion/resultados.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
 print(json.dumps({k:v for k,v in result.items() if k not in ['modelo3','modelo2']},indent=2))
 print('A=',m['A'],'\nB=',m['B'],'\nF=',m['F'],'\nL=',m['L'],'\nFd=',m['Fd'],'\nLd=',m['Ld'])

if __name__=='__main__':main()
