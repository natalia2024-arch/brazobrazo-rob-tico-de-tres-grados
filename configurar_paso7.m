function [p,d,c]=configurar_paso7()
% Ejemplo de simulacion de TORQUE; no ganancias listas para STEP/DIR.
p=parametros_robot3r(1,-1,false);
d=parametros_dinamicos_robot3r(p,5e-4,0.060);validar_dinamica_robot3r(d);
qr=[0;45;-90]*pi/180;
M=barras_analitico_robot3r(qr,zeros(3,1),p,d);mi=diag(M);
c.Ts=0.01;c.wn=8;c.zeta=1;c.pf=2;
c.Kp=mi*(c.wn^2+2*c.zeta*c.wn*c.pf);
c.Ki=mi*c.wn^2*c.pf;c.Kd=mi*(2*c.zeta*c.wn+c.pf);
c.mi=mi;c.lim=[0.30;3.00;0.60]; % Limites SUPUESTOS de simulacion, N*m.
c.tf=0.03;c.Tt=0.20;c.nsub=2;
end
