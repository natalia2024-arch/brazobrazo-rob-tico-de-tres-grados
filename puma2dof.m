function [qdd, M, V, G, Jg] = puma2dof(~,the2,the1d,the2d,tau1,tau2)
% PUMA 560 truncado a base y hombro. Datos del modelo de Peter Corke.
% Firma compatible con el modelo anterior: q1,q2,dq1,dq2,tau1,tau2.
% Angulos en rad, velocidades en rad/s y torques articulares en N*m.
% Sin carga externa, friccion ni eslabones 3 a 6.
% q1 es ciclica: la dinamica depende de dq1, pero no de q1.

m2 = 17.4;
g = 9.81;
Jbase = 0.35;
a2 = 0.4318;
r = [-0.3638; 0.0060; 0.2275]; % Centro de masa en el marco DH 2 [m]
Ixx = 0.130;
Iyy = 0.524;
Izz = 0.539;
Jm = 200e-6;
n1 = -62.6111;
n2 = 107.815;

u = a2 + r(1);
v = r(2);
w = r(3);
c = cos(the2);
s = sin(the2);
R = u*c - v*s;
H = u*s + v*c;

M11 = Jbase + Jm*n1^2 + Ixx*s^2 + Iyy*c^2 + m2*(R^2+w^2);
M12 = -m2*w*H;
M22 = Izz + m2*(u^2+v^2) + Jm*n2^2;
M = [M11, M12; M12, M22];

dM11 = 2*(Ixx-Iyy)*s*c - 2*m2*R*H;
dM12 = -m2*w*R;
V = [dM11*the1d*the2d + dM12*the2d^2;
     -0.5*dM11*the1d^2];
G = [0; m2*g*R];
Jg = [0, 0; 0, -m2*g*H]; % Jacobiano de G respecto a q

qdd = M \ ([tau1; tau2] - V - G);
end
