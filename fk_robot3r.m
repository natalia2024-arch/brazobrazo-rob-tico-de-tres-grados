function [T, info] = fk_robot3r(q, p)
% CINEMATICA DIRECTA PARAMETRICA: q=[q1;q2;q3] en radianes.
% T transforma coordenadas desde la herramienta hacia la base.
% No comunica con motores ni cambia el firmware.
assert(isnumeric(q) && isreal(q) && numel(q)==3 && all(isfinite(q(:))), ...
       'q debe contener tres angulos reales finitos en radianes.');
q = q(:);
% DH convencional: a, alpha, d, theta
A1 = dh_convencional(0, pi/2, p.h, q(1));
A2 = dh_convencional(p.a2, 0, p.d, q(2));
A3 = dh_convencional(0, 0, 0, q(3));
% Tx(LT)*Rx(-pi/2): situa el TCP y hace R(0)=I.
T3T = [1 0 0 p.LT; 0 0 1 0; 0 -1 0 0; 0 0 0 1];
T01=A1; T02=A1*A2; T03=T02*A3;
T = T03*T3T;
c1=cos(q(1)); s1=sin(q(1));
c23=cos(q(2)+q(3)); s23=sin(q(2)+q(3));
rho = p.a2*cos(q(2)) + p.LT*c23;
z = p.h + p.a2*sin(q(2)) + p.LT*s23;
R = [c1*c23, -s1, -c1*s23; ...
     s1*c23,  c1, -s1*s23; ...
        s23,   0,     c23];
pos = [c1*rho+s1*p.d; s1*rho-c1*p.d; z];
info.Tcerrada = [R pos; 0 0 0 1];
info.A1=A1; info.A2=A2; info.A3=A3; info.T3T=T3T;
info.T01=T01; info.T02=T02; info.T03=T03;
info.R=R; info.pos=pos;
info.error_producto=norm(T-info.Tcerrada,'fro');
info.fuera_intervalo = any(q<p.qmin | q>p.qmax);
% Puntos auxiliares para interpretar los desplazamientos:
info.O0=[0;0;0]; info.O1=T01(1:3,4);
z1=T01(1:3,3);
info.S=info.O1+p.delta38*z1; % Punto fisico propuesto del hombro
info.Q=info.O1+p.d*z1;      % Pie de la normal comun hacia el codo
info.E=T02(1:3,4); info.PT=T(1:3,4);
end

function A = dh_convencional(a, alpha, d, theta)
ct=cos(theta); st=sin(theta); ca=cos(alpha); sa=sin(alpha);
A=[ct -st*ca st*sa a*ct; ...
   st ct*ca -ct*sa a*st; ...
   0 sa ca d; ...
   0 0 0 1];
end
