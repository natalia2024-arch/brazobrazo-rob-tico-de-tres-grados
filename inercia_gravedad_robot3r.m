function [M,G,aux]=inercia_gravedad_robot3r(q,p,d)
% Modelo parametrico de cuerpos rigidos. Acepta q complejo INTERNAMENTE
% para derivacion por paso complejo: se usa .' (sin conjugacion).
q=q(:);c=cos(q(1));s=sin(q(1));z0=[0;0;1];z1=[s;-c;0];
O0=zeros(3,1);O1=[0;0;p.h];
R2=[c*cos(q(2)),-c*sin(q(2)),s; ...
    s*cos(q(2)),-s*sin(q(2)),-c;sin(q(2)),cos(q(2)),0];
b=q(2)+q(3);
R3=[c*cos(b),-c*sin(b),s;s*cos(b),-s*sin(b),-c;sin(b),cos(b),0];
E=O1+p.d*z1+p.a2*R2(:,1);
C2=E+R2*d.r2;C3=E+R3*d.r3;P=E+R3*d.rp;
V2=[cross(z0,C2-O0),cross(z1,C2-O1),zeros(3,1)];
W2=[z0,z1,zeros(3,1)];
V3=[cross(z0,C3-O0),cross(z1,C3-O1),cross(z1,C3-E)];
W3=[z0,z1,z1];
VP=[cross(z0,P-O0),cross(z1,P-O1),cross(z1,P-E)];
M=d.J0*diag([1,0,0])+d.m2*(V2.'*V2)+W2.'*(R2*d.I2*R2.')*W2 ...
  +d.m3*(V3.'*V3)+W3.'*(R3*d.I3*R3.')*W3+d.mp*(VP.'*VP);
M=(M+M.')/2;
gz=[0;0;d.g];G=d.m2*V2.'*gz+d.m3*V3.'*gz+d.mp*VP.'*gz;
aux=struct('C2',C2,'C3',C3,'P',P,'E',E,'R2',R2,'R3',R3, ...
 'Jv2',V2,'Jw2',W2,'Jv3',V3,'Jw3',W3,'Jvp',VP, ...
 'U',d.g*(d.m2*C2(3)+d.m3*C3(3)+d.mp*P(3)));
end
