% Verifica Jacobianos, velocidades, determinante, rangos y malla.
clear; clc; rng(20261128,'twister');
signos=[1 1;1 -1;-1 1;-1 -1];
maxFd=0;maxGeo=0;maxW=0;maxDet=0;n=0;delta=1e-6;
for es3d=[false,true]
    for s=1:4
        p=parametros_robot3r(signos(s,1),signos(s,2),es3d);
        for k=1:250
            q=p.qmin+(p.qmax-p.qmin).*rand(3,1);
            [Jv,Jw,J,m]=jacobiano_robot3r(q,p);[T,~]=fk_robot3r(q,p);
            Jfd=zeros(3);Wfd=zeros(3);
            for i=1:3
                dq=zeros(3,1);dq(i)=delta;
                [Tp,~]=fk_robot3r(q+dq,p);[Tm,~]=fk_robot3r(q-dq,p);
                Jfd(:,i)=(Tp(1:3,4)-Tm(1:3,4))/(2*delta);
                Rd=(Tp(1:3,1:3)-Tm(1:3,1:3))/(2*delta);
                S=Rd*T(1:3,1:3)';S=(S-S')/2;
                Wfd(:,i)=[S(3,2);S(1,3);S(2,1)];
            end
            maxFd=max(maxFd,norm(Jv-Jfd,'fro'));
            maxGeo=max(maxGeo,m.error_geometrico);
            maxW=max(maxW,norm(Jw-Wfd,'fro'));
            maxDet=max(maxDet,abs(det(Jv)-m.det_analitico));
            assert(m.rango_completo==3);
            qd=randn(3,1);carga=randn(6,1);
            assert(abs(qd'*(J'*carga)-(J*qd)'*carga)<1e-12);
            n=n+1;
        end
    end
end
assert(maxFd<1e-8&&maxW<1e-8&&maxGeo<1e-12&&maxDet<1e-12);
p=parametros_robot3r(1,-1,false);
[~,~,~,j0]=jacobiano_robot3r([0;0;0],p);
assert(j0.rango_posicion==2&&j0.rango_completo==3);
q2=pi/3;q3=acos(-p.a2*cos(q2)/p.LT)-q2;
[~,~,~,jr]=jacobiano_robot3r([0;q2;q3],p);
assert(jr.rango_posicion==2&&jr.rango_completo==3);
datos=malla_espacio_robot3r(p,[11,13,15]);
for i=1:50:datos.total
    [T,~]=fk_robot3r(datos.Q(:,i),p);
    assert(norm(T(1:3,4)-datos.P(:,i))<1e-12);
    [Q,~]=ik_robot3r(datos.P(:,i),p);
    assert(~isempty(Q));
end
% La cota vertical se alcanza dentro de los intervalos provisionales.
[Tz,~]=fk_robot3r([0;67.5;22.5]*pi/180,p);
assert(abs(Tz(3,4)-(p.h+p.a2*sin(67.5*pi/180)+p.LT))<1e-12);
fprintf('%d posturas verificadas en 8 escenarios.\n',n);
fprintf('Error max Jv por diferencias: %.3e m/rad\n',maxFd);
fprintf('Error max por productos cruzados: %.3e m/rad\n',maxGeo);
fprintf('Error max Jw por derivada de R: %.3e\n',maxW);
fprintf('Error max del determinante: %.3e\n',maxDet);
fprintf('Rangos singulares y comprobaciones de malla superados.\n');
