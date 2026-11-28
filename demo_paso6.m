% Ejecutar desde matlab/. EJEMPLO ILUSTRATIVO, no control de hardware.
clear;clc;close all;
p=parametros_robot3r(1,-1,false);
J0=5e-4; % kg*m^2: PARAMETRO SUPUESTO, no obtenido del NEMA o del CAD.
d=parametros_dinamicos_robot3r(p,J0,0.060);validar_dinamica_robot3r(d);
q=[0;45;-90]*pi/180;qd=zeros(3,1);
[M,C,G,aux]=dinamica_robot3r(q,qd,p,d);
fprintf('MODELO DE BARRAS EQUIVALENTES, PARAMETROS NO IDENTIFICADOS\n');
fprintf('M [kg*m^2]:\n');disp(M);fprintf('G [N*m]:\n');disp(G);
fprintf('Energia potencial U [J]: %.6f\n',aux.U);
r=evaluar_paso6(p,J0);graficar_paso6(r);
fprintf('Picos de |tau|, N*m, columnas 0/60/80 g:\n');disp(r.picos);
carpeta=fullfile(fileparts(mfilename('fullpath')),'..','resultados_matlab');
exportar_paso6(r,carpeta);
fprintf('Los torques son ARTICULARES ideales, no corrientes de motor.\n');
fprintf('Sin prueba de carga, eficiencia, friccion o seguimiento real.\n');
