"""Verificacion reproducible del modelo propuesto. No controla el robot.
Ejecutar con Python 3; requiere numpy, sympy y matplotlib.
Compara IK analitica con FK por matrices DH y genera figuras/datos.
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

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'verificacion'
FIG = ROOT / 'figuras'
DEG = np.pi / 180


def parametros(s38=1, s32=-1, es3d=False):
    return dict(a=math.sqrt(.18**2-.032**2) if es3d else .18,
                b=.181065, h=.0982, d=s38*.038+s32*.032,
                qmin=np.array([-150, -67.5, -135])*DEG,
                qmax=np.array([150, 67.5, 135])*DEG)


def dh(a, alpha, d, th):
    ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(alpha), math.sin(alpha)
    return np.array([[ct, -st*ca, st*sa, a*ct],
                     [st, ct*ca, -ct*sa, a*st],
                     [0, sa, ca, d], [0, 0, 0, 1.]])


def fk(q, p):
    A1 = dh(0, np.pi/2, p['h'], q[0])
    A2 = dh(p['a'], 0, p['d'], q[1])
    A3 = dh(0, 0, 0, q[2])
    tool = np.array([[1, 0, 0, p['b']], [0, 0, 1, 0],
                     [0, -1, 0, 0], [0, 0, 0, 1.]])
    return A1 @ A2 @ A3 @ tool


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


def simbolico():
    q1, q2, q3, a, b, d, h = sp.symbols('q1 q2 q3 a b d h', real=True)
    rho = a*sp.cos(q2)+b*sp.cos(q2+q3)
    zeta = a*sp.sin(q2)+b*sp.sin(q2+q3)
    pos = sp.Matrix([rho*sp.cos(q1)+d*sp.sin(q1),
                     rho*sp.sin(q1)-d*sp.cos(q1), h+zeta])
    identidades = [sp.trigsimp(pos[0]**2+pos[1]**2-rho**2-d**2),
                   sp.trigsimp(rho**2+zeta**2-a*a-b*b-2*a*b*sp.cos(q3)),
                   sp.trigsimp(pos[0]*sp.cos(q1)+pos[1]*sp.sin(q1)-rho),
                   sp.trigsimp(pos[0]*sp.sin(q1)-pos[1]*sp.cos(q1)-d)]
    detj = sp.trigsimp(sp.expand_trig(pos.jacobian([q1, q2, q3]).det()+rho*a*b*sp.sin(q3)))
    assert all(v == 0 for v in identidades) and detj == 0
    return dict(identidades_radial_planar_y_proyecciones=True, determinante_jacobiano=True)


def generar_figura(p, objetivo, soluciones):
    plt.rcParams.update({'font.size': 10, 'font.family': 'DejaVu Sans'})
    fig, axs = plt.subplots(1, 2, figsize=(11.2, 4.7), constrained_layout=True)
    # Vista superior ilustrativa: d=70 mm para que el desplazamiento sea legible.
    ax = axs[0]; d = .070; rho = .120; phi = 20*DEG
    goal = np.array([math.cos(phi)*rho+math.sin(phi)*d,
                     math.sin(phi)*rho-math.cos(phi)*d])
    th = np.linspace(0, 2*np.pi, 300)
    ax.plot(1000*d*np.cos(th), 1000*d*np.sin(th), '--', color='#8c99a4', lw=1.1)
    for signo, color in [(1, '#1764a1'), (-1, '#d0641e')]:
        rh = signo*rho
        q = math.atan2(goal[1], goal[0])+math.atan2(d, rh)
        foot = d*np.array([math.sin(q), -math.cos(q)])
        ax.plot([0, foot[0]*1000], [0, foot[1]*1000], color=color, lw=2)
        ax.plot([foot[0]*1000, goal[0]*1000], [foot[1]*1000, goal[1]*1000], color=color, lw=2,
                label=r'$\rho>0$' if signo == 1 else r'$\rho<0$')
        er = np.array([math.cos(q), math.sin(q)])*.036
        ax.annotate('', xy=1000*er, xytext=(0, 0), arrowprops=dict(arrowstyle='->', color=color))
    ax.scatter(*[0, 0], color='black', s=22); ax.text(-11, -14, 'O')
    ax.scatter(goal[0]*1000, goal[1]*1000, color='black', s=30)
    ax.text(goal[0]*1000+4, goal[1]*1000+6, 'P')
    ax.text(-90, 80, 'Circunferencia r = |d|', color='#52616b')
    ax.set(xlabel='x [mm]', ylabel='y [mm]', title='a) Dos ramas de base; ejemplo d = +70 mm')
    ax.set_aspect('equal'); ax.set_xlim(-95, 185); ax.set_ylim(-100, 105)
    ax.grid(alpha=.22); ax.legend(loc='lower right')
    ax = axs[1]
    # Soluciones con rho positivo del objetivo del ejemplo numerico.
    for j, (q, color) in enumerate(zip(soluciones, ['#1764a1', '#d0641e'])):
        e = p['a']*np.array([math.cos(q[1]), math.sin(q[1])])
        end = e+p['b']*np.array([math.cos(q[1]+q[2]), math.sin(q[1]+q[2])])
        ax.plot([0,e[0]*1000,end[0]*1000],[0,e[1]*1000,end[1]*1000],'-o',lw=2,
                color=color,label=f'Rama {j+1}: q3 = {q[2]/DEG:+.0f}°')
        ax.text(e[0]*1000-8,e[1]*1000+(9 if e[1]>0 else -15), f'E{j+1}', color=color)
    ax.text(-16, 8, 'Q'); ax.text(end[0]*1000+5, end[1]*1000+6, 'P')
    ax.set(xlabel=r'$\rho$ [mm]',ylabel=r'$z-h$ [mm]',title='b) Dos ramas de codo; ejemplo d = +6 mm')
    ax.set_aspect('equal'); ax.grid(alpha=.22); ax.legend(loc='upper center')
    ax.set_xlim(-25,355); ax.set_ylim(-130,170)
    fig.savefig(FIG/'ramas_inversa.pdf',bbox_inches='tight')
    fig.savefig(FIG/'ramas_inversa.png',dpi=170,bbox_inches='tight')
    plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True); FIG.mkdir(exist_ok=True)
    sim = simbolico(); rng = np.random.default_rng(20261128)
    count = 0; accepted = 0; epmax = 0.; eqmax = 0.
    for es3d in [False, True]:
        for s38, s32 in [(1,1),(1,-1),(-1,1),(-1,-1)]:
            p = parametros(s38,s32,es3d)
            for _ in range(250):
                q = rng.uniform(p['qmin'], p['qmax'])
                T = fk(q,p); Q, info = ik(T[:3,3],p,qref=q)
                assert Q and info['estado'] == 'ok'
                errq = min(np.linalg.norm(wrap(v-q)) for v in Q)
                assert errq < 1e-6
                eqmax = max(eqmax, float(errq))
                for v in Q:
                    ep = float(np.linalg.norm(fk(v,p)[:3,3]-T[:3,3]))
                    assert np.all(v>=p['qmin']-1e-9) and np.all(v<=p['qmax']+1e-9)
                    epmax = max(epmax, ep); accepted += 1
                count += 1
    p = parametros(); q = np.array([20,30,-60])*DEG; T = fk(q,p); target = T[:3,3]
    Qg, _ = ik(target,p,limites=False); Q, _ = ik(target,p)
    Qr, _ = ik(target,p,Rd=T[:3,:3])
    assert len(Qg)==4 and len(Q)==2 and len(Qr)==1
    rows=[]
    for i,v in enumerate(Qg):
        rows.append(dict(rama=i+1,q1_deg=v[0]/DEG,q2_deg=v[1]/DEG,q3_deg=v[2]/DEG,
                         dentro_limites=bool(np.all(v>=p['qmin']) and np.all(v<=p['qmax'])),
                         error_pos_m=float(np.linalg.norm(fk(v,p)[:3,3]-target))))
    with (OUT/'ejemplo_ramas.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    tests=[]
    def check(nombre, cond):
        assert cond, nombre
        tests.append(dict(prueba=nombre,superada=True))
    qx, inf = ik([0,0,p['h']],p); check('rechazo_region_radial',not qx and inf['estado']=='fuera_alcance_radial')
    qx, inf = ik([.5,0,p['h']],p); check('rechazo_exceso_longitud',not qx and inf['estado']=='fuera_alcance_longitudes')
    check('cuatro_ramas_genericas',len(Qg)==4);check('dos_ramas_dentro_limites',len(Q)==2)
    check('una_rama_con_orientacion_original',len(Qr)==1)
    Rx=np.array([[1,0,0],[0,math.cos(.2),-math.sin(.2)],[0,math.sin(.2),math.cos(.2)]])
    qx, _=ik(target,p,Rd=T[:3,:3]@Rx);check('rechazo_orientacion_incompatible',not qx)
    ext=fk([0,0,0],p); qx,inf=ik(ext[:3,3],p,limites=False)
    check('extension_ramas_fusionadas',0<len(qx)<=2)
    folded=fk([0,0,np.pi],p); qx, _=ik(folded[:3,3],p,limites=False)
    check('frontera_interna_planar',len(qx)>0)
    qx, _=ik(folded[:3,3],p);check('codo_plegado_fuera_limites',len(qx)==0)
    q2=np.pi/3;q3=math.acos(-p['a']*math.cos(q2)/p['b'])-q2
    tangent=fk([0,q2,q3],p); qx,inf=ik(tangent[:3,3],p)
    check('tangencia_radial_d_no_nulo',len(qx)>0)
    p0=p.copy();p0['d']=0
    t0=fk([0,q2,q3],p0); qx,inf=ik(t0[:3,3],p0,qref=[.7,q2,q3])
    check('familia_base_libre_d_cero',len(qx)>0 and inf['base_libre'])
    qx,inf=ik(t0[:3,3],p0,Rd=fk([.9,q2,q3],p0)[:3,:3])
    check('familia_base_libre_con_orientacion',len(qx)>0 and inf['base_libre'])
    pp=p.copy();pp['qmin']=pp['qmin'].copy();pp['qmax']=pp['qmax'].copy()
    pp['qmin'][0]=180*DEG;pp['qmax'][0]=480*DEG
    tt=fk(np.array([200,30,-60])*DEG,pp);qx,_=ik(tt[:3,3],pp,qref=np.array([200,30,-60])*DEG)
    check('equivalentes_dos_pi_en_intervalos',len(qx)>0 and abs(qx[0][0]-200*DEG)<1e-8)
    px=p.copy();px['b']=px['a'];qx,inf=ik([0, -p['d'], p['h']],px)
    check('familia_hombro_excepcional_detectada',not qx and inf['estado']=='familia_hombro_no_enumerada')
    result=dict(simbolico=sim,semilla=20261128,posturas_aleatorias=count,
                escenarios=8,soluciones_aceptadas_comprobadas=accepted,
                error_max_posicion_m=epmax,error_max_recuperacion_rad=eqmax,
                pruebas_especificas=tests,ejemplo_objetivo_mm=(1000*target).tolist(),
                ejemplo_ramas=rows,matlab_ejecutado=False,
                alcance='Consistencia del modelo propuesto; no validacion experimental.')
    (OUT/'resultados.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    generar_figura(p,target,Q)
    print(json.dumps({k:v for k,v in result.items() if k not in ['ejemplo_ramas','pruebas_especificas']},indent=2,ensure_ascii=False))
    print('Pruebas especificas:',len(tests),'superadas')
    print('Ramas ejemplo:',json.dumps(rows,indent=2))


if __name__ == '__main__': main()
