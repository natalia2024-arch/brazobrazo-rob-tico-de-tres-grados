% Verificacion a ejecutar por el usuario en MATLAB; no ensayo de hardware.
clear;clc;[p,d,c]=configurar_paso7();
q0=[0;45;-90]*pi/180;M=barras_analitico_robot3r(q0,zeros(3,1),p,d);
Z=zeros(3);I=eye(3);
A=[Z,I,Z;-M\diag(c.Kp),-M\diag(c.Kd),-M\diag(c.Ki);I,Z,Z];
Api=[Z,I,Z;-M\diag(c.Kp),Z,-M\diag(c.Ki);I,Z,Z];
assert(max(real(eig(A)))<0);assert(max(real(eig(Api)))>0);
r=simular_paso7(p,d,c,'PID_G',.06);assert(strcmp(r.estado,'completa'));
assert(all(max(abs(r.datos(:,14:16)),[],1)<=c.lim'+1e-12));
cf=c;cf.nsub=4;rf=simular_paso7(p,d,cf,'PID_G',.06);
err=max(max(abs(r.datos(:,2:7)-rf.datos(:,2:7))));assert(err<1e-5);
fprintf('PID estable en linealizacion ideal; PI inestable; refinamiento %.3e.\n',err);
disp('Verificaciones pasadas; no equivale a validacion experimental.');
