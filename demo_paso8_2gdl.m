% Caso de la consigna: base/hombro; codo idealmente fijo en -90 grados.
clear;clc;close all;m=disenar_paso8(linealizar_paso8([1 2]));
disp(m.A);disp(m.B);disp(m.F);disp(m.L);
Ac=[m.A,-m.B*m.F;m.L*m.C,m.A-m.B*m.F-m.L*m.C];
sys=ss(Ac,zeros(8,1),[m.C,zeros(2,4)],zeros(2,1));
t=(0:.01:4)';x0=[[3;-3;0;0]*pi/180;zeros(4,1)];
[y,t]=initial(sys,x0,t);figure;plot(t,y*180/pi);grid on;xlabel('Tiempo [s]');ylabel('Desviacion [grados]');legend('Base','Hombro');
frecuencia_paso8(m,false);
disp('Esta prueba usa la planta LINEAL 2 GDL sin saturacion; no prueba fijacion fisica del codo.');
