function dx=derivada_planta_s9(x,u,p)
%#codegen
% Planta de BARRAS del paso 6. x=[q;qd], u torque TOTAL N*m.
% p=[a;L;b1;b2;m2;m3;J0;mp;g]. Sin estados ocultos ni inv(M).
x=x(:);u=u(:);p=p(:);
a=p(1);L=p(2);b1=p(3);b2=p(4);d=b1+b2;
m2=p(5);m3=p(6);J0=p(7);mp=p(8);g=p(9);
A=a*a*(m2/3+m3+mp);B=a*L*(m3/2+mp);D=L*L*(m3/3+mp);
H=m2*((b1+b2/2)^2+b2*b2/12)+(m3+mp)*d*d;
E=a*(m2*(b1/2+b2/3)+d*(m3+mp));F=d*L*(m3/2+mp);
P=g*a*(m2/2+m3+mp);Q=g*L*(m3/2+mp);
q2=x(2);q3=x(3);b=q2+q3;w=x(4:6);
c2=cos(q2);s2=sin(q2);cb=cos(b);sb=sin(b);
f=J0+H+A*c2*c2+2*B*c2*cb+D*cb*cb;
M=[f,-E*s2-F*sb,-F*sb; ...
   -E*s2-F*sb,A+2*B*cos(q3)+D,B*cos(q3)+D; ...
   -F*sb,B*cos(q3)+D,D];
f2=-A*sin(2*q2)-2*B*sin(2*q2+q3)-D*sin(2*b);
f3=-2*B*c2*sb-D*sin(2*b);
v=[f2*w(1)*w(2)+f3*w(1)*w(3)-E*c2*w(2)^2-F*cb*(w(2)+w(3))^2; ...
   -0.5*f2*w(1)^2-B*sin(q3)*(2*w(2)*w(3)+w(3)^2); ...
   -0.5*f3*w(1)^2+B*sin(q3)*w(2)^2];
G=[0;P*c2+Q*cb;Q*cb];
dx=zeros(6,1);dx(1:3)=w;dx(4:6)=M\(u-v-G);
end
