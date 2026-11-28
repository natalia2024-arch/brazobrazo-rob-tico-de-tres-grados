"""Verificacion independiente de las formulas. No ejecuta los archivos MATLAB."""
from pathlib import Path
import csv,json
import numpy as np
import sympy as sp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
def dh(a,alpha,d,t):
    c,s=np.cos(t),np.sin(t);ca,sa=np.cos(alpha),np.sin(alpha)
    return np.array([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1.]])
def matrices(q,d,a2=.180):
    A1=dh(0,np.pi/2,.0982,q[0]);A2=dh(a2,0,d,q[1]);A3=dh(0,0,0,q[2])
    G=np.array([[1,0,0,.181065],[0,0,1,0],[0,-1,0,0],[0,0,0,1.]])
    return A1,A2,A3,G
def closed(q,d,a2=.180):
    c1,s1=np.cos(q[0]),np.sin(q[0]);c,s=np.cos(q[1]+q[2]),np.sin(q[1]+q[2])
    rho=a2*np.cos(q[1])+.181065*c
    R=np.array([[c1*c,-s1,-c1*s],[s1*c,c1,-s1*s],[s,0,c]])
    p=np.array([c1*rho+s1*d,s1*rho-c1*d,.0982+a2*np.sin(q[1])+.181065*s])
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=p
    return T

# Comprobacion simbolica de toda la matriz, no solo casos particulares.
q1,q2,q3,h,a,L,d=sp.symbols('q1 q2 q3 h a L d',real=True)
def sd(a,alpha,d,t):
    c,s=sp.cos(t),sp.sin(t);ca,sa=sp.cos(alpha),sp.sin(alpha)
    return sp.Matrix([[c,-s*ca,s*sa,a*c],[s,c*ca,-c*sa,a*s],[0,sa,ca,d],[0,0,0,1]])
G=sp.Matrix([[1,0,0,L],[0,0,1,0],[0,-1,0,0],[0,0,0,1]])
P=sd(0,sp.pi/2,h,q1)*sd(a,0,d,q2)*sd(0,0,0,q3)*G
c1,s1=sp.cos(q1),sp.sin(q1);c,s=sp.cos(q2+q3),sp.sin(q2+q3)
rho=a*sp.cos(q2)+L*c
R=sp.Matrix([[c1*c,-s1,-c1*s],[s1*c,c1,-s1*s],[s,0,c]])
T=R.row_join(sp.Matrix([c1*rho+s1*d,s1*rho-c1*d,h+a*sp.sin(q2)+L*s]))
T=T.col_join(sp.Matrix([[0,0,0,1]]))
assert all(sp.trigsimp(x)==0 for x in P-T)
assert all(sp.trigsimp(x)==0 for x in R.T*R-sp.eye(3))
assert sp.trigsimp(R.det()-1)==0

rng=np.random.default_rng(20261128)
lo=np.deg2rad([-150,-67.5,-135]);hi=-lo
err=np.zeros(4);rows=[];cases=np.array([[0,0,0],[90,0,0],[0,30,0],[0,0,60],[20,30,-60]])
for s38,s32 in [(1,1),(1,-1),(-1,1),(-1,-1)]:
    dd=.038*s38+.032*s32
    for deg in cases:
        Z=closed(np.deg2rad(deg),dd)
        rows.append([s38,s32,dd*1000,*deg,*list(Z[:3,3]*1000)])
    for _ in range(250):
        qq=rng.uniform(lo,hi);M=matrices(qq,dd);A=M[0]@M[1]@M[2]@M[3];C=closed(qq,dd);RR=A[:3,:3]
        Rz=np.array([[np.cos(qq[0]),-np.sin(qq[0]),0],[np.sin(qq[0]),np.cos(qq[0]),0],[0,0,1.]])
        v=Rz@np.array([.180*np.cos(qq[1])+.181065*np.cos(qq[1]+qq[2]),-dd,0])
        v[2]=.0982+.180*np.sin(qq[1])+.181065*np.sin(qq[1]+qq[2])
        ee=[np.linalg.norm(A-C),np.linalg.norm(RR.T@RR-np.eye(3)),abs(np.linalg.det(RR)-1),np.linalg.norm(v-A[:3,3])]
        err=np.maximum(err,ee)
    assert np.allclose(closed([0,0,0],dd)[:3,3],[.361065,-dd,.0982],atol=1e-14)
assert max(err)<1e-12
with (ROOT/'verificacion/casos_numericos.csv').open('w') as f:
    w=csv.writer(f);w.writerow(['s38','s32','d_mm','q1_deg','q2_deg','q3_deg','x_mm','y_mm','z_mm']);w.writerows(rows)
res={'comprobacion_simbolica':'identidad exacta de producto DH, R.T R y det(R)',
     'configuraciones_aleatorias':1000,'semilla':20261128,
     'error_max_producto':float(err[0]),'error_max_ortogonalidad':float(err[1]),
     'error_max_determinante':float(err[2]),'error_max_suma_geometrica':float(err[3]),
     'a2_si_180_es_distancia_3d_m':float(np.sqrt(.180**2-.032**2)),
     'matlab_ejecutado':False,'nota':'Comprobaciones algebraicas del modelo propuesto; no validacion del prototipo.'}
(ROOT/'verificacion/resultados.json').write_text(json.dumps(res,indent=2,ensure_ascii=False))

# Ilustracion numerica de los marcos del escenario (s38,s32)=(+1,-1).
qq=np.deg2rad([25,30,-60]);dd=.006;A1,A2,A3,G=matrices(qq,dd)
T02=A1@A2;T03=T02@A3;TT=T03@G
O=np.zeros(3);O1=A1[:3,3];S=O1+.038*A1[:3,2];Q=O1+dd*A1[:3,2];E=T02[:3,3];PT=TT[:3,3]
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10})
fig=plt.figure(figsize=(10,5.4));ax=fig.add_subplot(121,projection='3d')
def line(points,**kw):
    z=np.array(points)*1000;ax.plot(z[:,0],z[:,1],z[:,2],**kw)
line([O,O1],color='gray',lw=3);line([S,E,PT],color='#153b60',lw=3,marker='o')
line([O1,S,Q],color='gray',ls='--');line([Q,E],color='gray',ls=':')
for frame,label,size,delta in [(np.eye(4),'0',40,[0,-15,-15]),(A1,'1',35,[0,15,18]),(T03,'2,3',35,[-12,0,20]),(TT,'T',35,[-15,22,-20])]:
    o=frame[:3,3]*1000
    for j,color in enumerate(['#c0392b','#238443','#225ea8']):
        v=frame[:3,j]*size;ax.quiver(*o,*v,color=color,arrow_length_ratio=.17)
    ax.text(*(o+np.array(delta)),'{'+label+'}',fontsize=10)
ax.text(*(S*1000+[-18,-5,0]),'S',color='gray')
ax.set(xlabel='x₀ [mm]',ylabel='y₀ [mm]',zlabel='z₀ [mm]')
ax.set_xlim(-30,380);ax.set_ylim(-70,210);ax.set_zlim(-30,250)
ax.set_box_aspect([1.5,1,1]);ax.view_init(24,-62)
ax.set_title('Ejemplo: q = [25°, 30°, −60°]\nd = +6 mm, signos ilustrativos',pad=15,fontsize=11)
ax2=fig.add_subplot(122);ax2.set_aspect('equal');ax2.axis('off')
for ang,color,ls,lab in [(np.deg2rad(30),'#153b60','-','2'),(np.deg2rad(-30),'#c0392b','--','3')]:
    for rot,tag in [(0,'x'),(np.pi/2,'y')]:
        a=ang+rot;v=np.array([np.cos(a),np.sin(a)])*.87
        ax2.annotate('',xy=v,xytext=(0,0),arrowprops={'arrowstyle':'->','color':color,'lw':2,'linestyle':ls})
        ax2.text(*(v*1.15),tag+'_'+lab,color=color,ha='center',va='center')
ax2.plot(0,0,'o',mfc='white',mec='black',ms=11);ax2.plot(0,0,'k.',ms=4)
ax2.text(-.65,-.45,'O₂ = O₃ = E\nz₂ = z₃',ha='center')
ax2.set_xlim(-1.1,1.3);ax2.set_ylim(-.8,1.4)
ax2.set_title('Detalle en el plano de elevación\nLos marcos 2 y 3 comparten origen',fontsize=11)
fig.text(.5,.025,'Modelo geométrico propuesto. Rojo: x; verde: y; azul: z en la vista 3D. No es una medición CAD.',ha='center',fontsize=9)
fig.subplots_adjust(bottom=.12,top=.85,wspace=.22)
fig.savefig(ROOT/'figuras/marcos_3r.pdf',bbox_inches='tight')
fig.savefig(ROOT/'figuras/marcos_3r.png',dpi=190,bbox_inches='tight')
plt.close(fig)
print(json.dumps(res,indent=2,ensure_ascii=False))
print('CASOS d=6 mm:')
for r in rows:
    if r[0:2]==[1,-1]:print(r)
