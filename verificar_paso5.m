% Comprobaciones del plan, del perfil y de la nueva derivada del Jacobiano.
clear;clc;rng(20261128,'twister');
p=parametros_robot3r(1,-1,false);cfg=configurar_paso5(p);tr=planificar_paso5(p,cfg);
assert(abs(tr.t(end)-38.27)<1e-9&&numel(tr.t)==3828);
assert(norm(tr.q(:,1)-tr.q(:,end))<1e-10);
assert(max(abs(tr.beta+pi/4))<1e-9);
assert(all(tr.pos(3,:)>0));
for k=1:numel(tr.fases)
    f=tr.fases(k);i=f.origen+1;j=f.destino+1;
    [qa,va,aa]=perfil_quintico(tr.Qpuntos(:,i),tr.Qpuntos(:,j),f.duracion_s,[0,f.duracion_s]);
    assert(norm(qa(:,1)-tr.Qpuntos(:,i))<1e-10&&norm(qa(:,2)-tr.Qpuntos(:,j))<1e-10);
    assert(max(abs(va(:)))<1e-12&&max(abs(aa(:)))<1e-12);
    if k<numel(tr.fases),assert(f.destino==tr.fases(k+1).origen);end
end
assert(tr.garra(1)==0&&tr.garra(end)==0);
for e=1:numel(tr.eventos)
    [err,ind]=min(abs(tr.t-tr.eventos(e).t_s));
    assert(err<1e-10&&tr.garra(ind)==tr.eventos(e).garra_ref);
    assert(norm(tr.qd(:,ind))<1e-10&&norm(tr.qdd(:,ind))<1e-10);
end
signos=[1 1;1 -1;-1 1;-1 -1];n=0;errJv=0;errJw=0;errA=0;
dt=1e-6;
for es3d=[false,true]
    for s=1:4
        p=parametros_robot3r(signos(s,1),signos(s,2),es3d);
        for k=1:250
            q=p.qmin+(p.qmax-p.qmin).*rand(3,1);qd=randn(3,1);qdd=randn(3,1);
            [Jvd,Jwd]=jacobiano_derivada_robot3r(q,qd,p);
            [Jp,Wp]=jacobiano_robot3r(q+dt*qd,p);
            [Jm,Wm]=jacobiano_robot3r(q-dt*qd,p);
            errJv=max(errJv,norm(Jvd-(Jp-Jm)/(2*dt),'fro'));
            errJw=max(errJw,norm(Jwd-(Wp-Wm)/(2*dt),'fro'));
            [Jv,~,~,~]=jacobiano_robot3r(q,p);
            qp=q+dt*qd+0.5*dt^2*qdd;qm=q-dt*qd+0.5*dt^2*qdd;
            [Jp,~,~,~]=jacobiano_robot3r(qp,p);[Jm,~,~,~]=jacobiano_robot3r(qm,p);
            aFD=(Jp*(qd+dt*qdd)-Jm*(qd-dt*qdd))/(2*dt);
            errA=max(errA,norm(aFD-(Jv*qdd+Jvd*qd)));n=n+1;
        end
    end
end
assert(errJv<1e-8&&errJw<1e-8&&errA<1e-8);
fprintf('Plan: limites, extremos, continuidad C2 y eventos comprobados.\n');
fprintf('%d posturas aleatorias; errores max Jvd %.3e, Jwd %.3e, aceleracion %.3e.\n', ...
        n,errJv,errJw,errA);
% No se abre ningun puerto ni se mueve el prototipo.
