% Comprobaciones de inversa/directa; no requiere toolboxes especializados.
clear; clc; rng(20261128,'twister');
signos=[1 1;1 -1;-1 1;-1 -1];
n=0; maxError=0; maxRecuperacion=0;
for es3d=[false,true]
    for s=1:4
        p=parametros_robot3r(signos(s,1),signos(s,2),es3d);
        for j=1:250
            q=p.qmin+(p.qmax-p.qmin).*rand(3,1);
            [T,~]=fk_robot3r(q,p);
            [Q,info]=ik_robot3r(T(1:3,4),p,struct('qref',q));
            assert(~isempty(Q),'Se perdio una postura alcanzable.');
            dist=atan2(sin(Q-q),cos(Q-q));
            recuperacion=min(sqrt(sum(dist.^2,1)));
            assert(recuperacion<1e-6,'No se recupero la postura original.');
            maxRecuperacion=max(maxRecuperacion,recuperacion);
            for k=1:size(Q,2)
                [Tr,~]=fk_robot3r(Q(:,k),p);
                err=norm(Tr(1:3,4)-T(1:3,4));
                assert(err<1e-9); maxError=max(maxError,err);
                assert(all(Q(:,k)>=p.qmin-1e-9 & Q(:,k)<=p.qmax+1e-9));
            end
            assert(strcmp(info.estado,'ok')); n=n+1;
        end
    end
end
p=parametros_robot3r(1,-1,false);
q=[20;30;-60]*pi/180; [T,~]=fk_robot3r(q,p);
[Q,~]=ik_robot3r(T(1:3,4),p,struct('aplicar_limites',false));
assert(size(Q,2)==4);
[Q,~]=ik_robot3r(T(1:3,4),p); assert(size(Q,2)==2);
[Q,~]=ik_robot3r(T(1:3,4),p,struct('Rd',T(1:3,1:3)));
assert(size(Q,2)==1);
[Q,infR]=ik_robot3r([0;0;p.h],p);
assert(isempty(Q)&&strcmp(infR.estado,'fuera_alcance_radial'));
[Q,infL]=ik_robot3r([0.5;0;p.h],p);
assert(isempty(Q)&&strcmp(infL.estado,'fuera_alcance_longitudes'));
% Extension del codo: las dos ramas del codo se fusionan.
[T,~]=fk_robot3r([0;0;0],p);
[Q,~]=ik_robot3r(T(1:3,4),p); assert(~isempty(Q));
% Tangencia radial rho=0 con d no nulo.
q2=pi/3; q3=acos(-p.a2*cos(q2)/p.LT)-q2;
[T,~]=fk_robot3r([0;q2;q3],p);
[Q,~]=ik_robot3r(T(1:3,4),p); assert(~isempty(Q));
% Caso auxiliar d=0: existe una familia de angulos de base.
p0=p; p0.d=0;
[T,~]=fk_robot3r([0;q2;q3],p0);
[Q,inf0]=ik_robot3r(T(1:3,4),p0,struct('qref',[0.7;q2;q3]));
assert(~isempty(Q)&&inf0.base_libre);
% Una orientacion que no pertenece a Rz(q1)Ry(-q2-q3) se rechaza.
[T,~]=fk_robot3r([20;30;-60]*pi/180,p);
Rx=[1 0 0;0 cos(0.2) -sin(0.2);0 sin(0.2) cos(0.2)];
[Q,~]=ik_robot3r(T(1:3,4),p,struct('Rd',T(1:3,1:3)*Rx));
assert(isempty(Q));
fprintf('%d posturas aleatorias recuperadas en 8 escenarios.\n',n);
fprintf('Error maximo de posicion: %.3e m\n',maxError);
fprintf('Error maximo de recuperacion angular: %.3e rad\n',maxRecuperacion);
fprintf('Pruebas de ramas, orientacion, limites y fronteras superadas.\n');
