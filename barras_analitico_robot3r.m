function [M,v,G,coef]=barras_analitico_robot3r(q,qd,p,d)
% Expresion cerrada INDEPENDIENTE para el ejemplo de barras uniformes.
% No usar como formula general si se cambian r2/r3/I2/I3/rp.
assert(strcmp(d.etiqueta,'barras_ilustrativas_no_identificadas'));
q=q(:);qd=qd(:);a=p.a2;L=p.LT;d0=p.d;b1=p.delta38;b2=p.delta32;
A=a^2*(d.m2/3+d.m3+d.mp);B=a*L*(d.m3/2+d.mp);
D=L^2*(d.m3/3+d.mp);
H=d.m2*((b1+b2/2)^2+b2^2/12)+(d.m3+d.mp)*d0^2;
E=a*(d.m2*(b1/2+b2/3)+d0*(d.m3+d.mp));
F=d0*L*(d.m3/2+d.mp);
P=d.g*a*(d.m2/2+d.m3+d.mp);Q=d.g*L*(d.m3/2+d.mp);
c2=cos(q(2));s2=sin(q(2));b=q(2)+q(3);cb=cos(b);sb=sin(b);
f=d.J0+H+A*c2^2+2*B*c2*cb+D*cb^2;
M=[f,-E*s2-F*sb,-F*sb; ...
   -E*s2-F*sb,A+2*B*cos(q(3))+D,B*cos(q(3))+D; ...
   -F*sb,B*cos(q(3))+D,D];
f2=-A*sin(2*q(2))-2*B*sin(2*q(2)+q(3))-D*sin(2*b);
f3=-2*B*c2*sb-D*sin(2*b);
v=[f2*qd(1)*qd(2)+f3*qd(1)*qd(3)-E*c2*qd(2)^2-F*cb*(qd(2)+qd(3))^2; ...
   -0.5*f2*qd(1)^2-B*sin(q(3))*(2*qd(2)*qd(3)+qd(3)^2); ...
   -0.5*f3*qd(1)^2+B*sin(q(3))*qd(2)^2];
G=[0;P*c2+Q*cb;Q*cb];
coef=struct('A',A,'B',B,'D',D,'H',H,'E',E,'F',F,'P',P,'Q',Q);
end
