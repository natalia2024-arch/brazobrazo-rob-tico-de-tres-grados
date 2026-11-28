"""Control PI/PID muestreado de una planta de barras ilustrativa, sin hardware."""
from pathlib import Path
import csv,json
import numpy as np
from scipy.linalg import eigvals
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from modelo_paso6 import geometria,parametros_dyn,reducida

ROOT=Path(__file__).resolve().parents[1];TS=.01

def configurar():
 p=geometria();d=parametros_dyn(p,5e-4,.06)
 M,_,_=reducida(np.deg2rad([0,45,-90]),np.zeros(3),p,d);mi=np.diag(M)
 wn=8.;zeta=1.;pf=2.
 return p,d,dict(Kp=mi*(wn**2+2*zeta*wn*pf),Ki=mi*wn**2*pf,
  Kd=mi*(2*zeta*wn+pf),lim=np.array([.30,3.,.60]),tf=.03,Tt=.20,
  wn=wn,zeta=zeta,pf=pf,mi=mi)

def planta(x,u,p,d):
 q=x[:3];v=x[3:];M,c,G=reducida(q,v,p,d)
 return np.r_[v,np.linalg.solve(M,u-c-G)]

def avanzar(x,u,p,d,nsub=2):
 h=TS/nsub
 for _ in range(nsub):
  k1=planta(x,u,p,d);k2=planta(x+h*k1/2,u,p,d)
  k3=planta(x+h*k2/2,u,p,d);k4=planta(x+h*k3,u,p,d)
  x=x+h*(k1+2*k2+2*k3+k4)/6
 return x

def correr(ref,p,nom,c,modo='PID_G',mp=.06,nsub=2):
 d=parametros_dyn(p,5e-4,mp);qref=np.column_stack([ref[f'q{i}_rad'] for i in [1,2,3]])
 vref=np.column_stack([ref[f'qd{i}_rad_s'] for i in [1,2,3]])
 N=len(ref);x=np.r_[qref[0],np.zeros(3)];integ=np.zeros(3);prev=x[:3].copy();vf=np.zeros(3)
 alpha=np.exp(-TS/c['tf']);kd=np.zeros(3) if modo=='PI_G' else c['Kd'];filas=[];stop='completa'
 for k in range(N):
  e=qref[k]-x[:3];vf=alpha*vf+(1-alpha)*(x[:3]-prev)/TS
  grav=reducida(x[:3],np.zeros(3),p,nom)[2] if modo!='PID' else np.zeros(3)
  ur=c['Kp']*e+c['Ki']*integ+kd*(vref[k]-vf)+grav
  u=np.clip(ur,-c['lim'],c['lim']);sat=abs(ur-u)>1e-12
  filas.append(np.r_[ref['t_s'][k],x,qref[k],e,u,ur,integ,vf,sat.astype(float)])
  if k==N-1:break
  integ+=TS*(e+(u-ur)/(c['Ki']*c['Tt']));prev=x[:3].copy();x=avanzar(x,u,p,d,nsub)
  if np.any(x[:3]<p['qmin']) or np.any(x[:3]>p['qmax']) or not np.all(np.isfinite(x)):
   stop='salida_de_limites_articulares';break
 data=np.array(filas);duration=float(data[-1,0]);err=data[:,10:13];tau=data[:,13:16]
 m=dict(estado=stop,tiempo_s=duration,muestras=len(data),
  rmse_deg=np.rad2deg(np.sqrt(np.mean(err**2,axis=0))).tolist(),
  max_error_deg=np.rad2deg(np.max(abs(err),axis=0)).tolist(),
  final_error_deg=np.rad2deg(err[-1]).tolist(),pico_torque_Nm=np.max(abs(tau),axis=0).tolist(),
  saturacion_porcentaje=(100*np.mean(data[:,-3:],axis=0)).tolist(),
  integral_tau2_Nm2s=np.trapezoid(tau**2,data[:,0],axis=0).tolist())
 return data,m

def polos_continuos(p,d,c,kd):
 M,_,_=reducida(np.deg2rad([0,45,-90]),np.zeros(3),p,d)
 Z=np.zeros((3,3));I=np.eye(3)
 A=np.block([[Z,I,Z],[-np.linalg.solve(M,np.diag(c['Kp'])),-np.linalg.solve(M,np.diag(kd)),-np.linalg.solve(M,np.diag(c['Ki']))],[I,Z,Z]])
 return eigvals(A)

def mapas_discretos(p,d,c):
 # Jacobiano del paso discreto completo: q,qd,z,q_anterior,v_filtro.
 qr=np.deg2rad([0,45,-90]);base=np.r_[qr,np.zeros(6),qr,np.zeros(3)]
 a=np.exp(-TS/c['tf'])
 def step(w):
  q=w[:3];e=qr-q;vf=a*w[12:15]+(1-a)*(q-w[9:12])/TS
  G=reducida(q,np.zeros(3),p,d)[2]
  ur=c['Kp']*e+c['Ki']*w[6:9]-c['Kd']*vf+G
  u=np.clip(ur,-c['lim'],c['lim']);xn=avanzar(w[:6].copy(),u,p,d)
  zn=w[6:9]+TS*(e+(u-ur)/(c['Ki']*c['Tt']))
  return np.r_[xn,zn,q,vf]
 eps=1e-6;J=np.column_stack([(step(base+np.eye(15)[i]*eps)-step(base-np.eye(15)[i]*eps))/(2*eps) for i in range(15)])
 return eigvals(J)

def graficar(ref,runs):
 figdir=ROOT/'figuras';figdir.mkdir(exist_ok=True);plt.rcParams.update({'font.size':10})
 qref=np.column_stack([ref[f'q{i}_rad'] for i in [1,2,3]])
 styles=[('PI_G','PI + G','#b43d35'),('PID','PID sin G','#e19524'),('PID_G','PID + G','#17679b')]
 fig,axs=plt.subplots(3,1,figsize=(8.8,7),sharex=True,layout='constrained')
 for i,ax in enumerate(axs):
  ax.plot(ref['t_s'],np.rad2deg(qref[:,i]),'k--',lw=1.3,label='Referencia')
  for key,label,col in styles:
   z=runs[key];ax.plot(z[:,0],np.rad2deg(z[:,i+1]),color=col,label=label,alpha=.9)
  ax.set_ylabel(['Base [grados]','Hombro [grados]','Codo [grados]'][i]);ax.grid(alpha=.2)
 axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=4,fontsize=9)
 axs[0].set_title('Seguimiento simulado; PI detenido al salir de límites',pad=30);axs[-1].set_xlabel('Tiempo [s]')
 fig.savefig(figdir/'seguimiento.pdf');fig.savefig(figdir/'seguimiento.png',dpi=150);plt.close(fig)
 fig,axs=plt.subplots(3,1,figsize=(8.8,7),sharex=True,layout='constrained')
 for i,ax in enumerate(axs):
  for key,label,col in styles[1:]:
   z=runs[key];ax.plot(z[:,0],np.rad2deg(z[:,10+i]),color=col,label=label)
  ax.set_ylabel(['e base [grados]','e hombro [grados]','e codo [grados]'][i]);ax.grid(alpha=.2)
 axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=2);axs[0].set_title('Error: efecto de compensar la gravedad',pad=30);axs[-1].set_xlabel('Tiempo [s]')
 fig.savefig(figdir/'errores.pdf');fig.savefig(figdir/'errores.png',dpi=150);plt.close(fig)
 fig,axs=plt.subplots(3,1,figsize=(8.8,7),sharex=True,layout='constrained')
 for i,ax in enumerate(axs):
  for key,label,col in styles[1:]:
   z=runs[key];ax.plot(z[:,0],z[:,13+i],color=col,label=label)
  ax.axhline([.3,3,.6][i],color='#999',ls=':',lw=.8);ax.axhline(-[.3,3,.6][i],color='#999',ls=':',lw=.8)
  ax.set_ylabel(['Base [N m]','Hombro [N m]','Codo [N m]'][i]);ax.grid(alpha=.2)
 axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.01),ncol=2);axs[0].set_title('Torque articular y límites supuestos de simulación',pad=30);axs[-1].set_xlabel('Tiempo [s]')
 fig.savefig(figdir/'torques.pdf');fig.savefig(figdir/'torques.png',dpi=150);plt.close(fig)

def main():
 p,d,c=configurar();ref=np.genfromtxt(ROOT/'datos_referencia/referencias.csv',delimiter=',',names=True)
 out=ROOT/'resultados_python';out.mkdir(exist_ok=True);runs={};metrics={}
 names=['t_s']+[f'q{i}_rad' for i in [1,2,3]]+[f'qd{i}_rad_s' for i in [1,2,3]]+[f'qr{i}_rad' for i in [1,2,3]]+[f'e{i}_rad' for i in [1,2,3]]+[f'tau{i}_Nm' for i in [1,2,3]]+[f'tau_raw{i}_Nm' for i in [1,2,3]]+[f'z{i}_rad_s' for i in [1,2,3]]+[f'vf{i}_rad_s' for i in [1,2,3]]+[f'sat{i}' for i in [1,2,3]]
 for key,mode,mp in [('PI_G','PI_G',.06),('PID','PID',.06),('PID_G','PID_G',.06),('PID_G_80g','PID_G',.08)]:
  data,m=correr(ref,p,d,c,mode,mp);runs[key]=data;metrics[key]=m
  np.savetxt(out/f'{key}.csv',data,delimiter=',',header=','.join(names),comments='')
 good=runs['PID_G'];fine,_=correr(ref,p,d,c,'PID_G',.06,nsub=4)
 errfine=float(np.max(abs(good[:,1:7]-fine[:,1:7])));assert errfine<1e-5
 poles=polos_continuos(p,d,c,c['Kd']);pi=polos_continuos(p,d,c,np.zeros(3));disc=mapas_discretos(p,d,c)
 assert np.max(poles.real)<0 and max(abs(disc))<1 and np.max(pi.real)>0
 assert all(metrics[x]['estado']=='completa' for x in ['PID','PID_G','PID_G_80g'])
 assert np.max(abs(good[:,13:16])-c['lim'])<1e-12
 payload_error=float(np.max(abs(runs['PID_G_80g'][:,10:13])))*180/np.pi
 result=dict(config={k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in c.items()},Ts_s=TS,
  planta='barras ilustrativas del paso 6, J0 supuesto 0.0005 kg m2; Bv=0',
  polos_PID_ideal=[[float(z.real),float(z.imag)] for z in poles],polos_PI_ideal=[[float(z.real),float(z.imag)] for z in pi],
  radio_espectral_mapa_discreto=float(max(abs(disc))),error_refinamiento_RK4_estado=errfine,
  metricas=metrics,max_error_80g_deg=payload_error,matlab_ejecutado=False)
 (ROOT/'verificacion/resultados.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n');graficar(ref,runs)
 print(json.dumps(result,indent=2,ensure_ascii=False))

if __name__=='__main__':main()
