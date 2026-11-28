function r=simular_paso7(p,dnom,c,modo,mp,archivo)
% ZOH de torque, RK4 a Ts/nsub. Modelo cerrado de BARRAS del paso 6.
% Se detiene si sale de limites; no recorta angulos artificialmente.
if nargin<6
 archivo=fullfile(fileparts(mfilename('fullpath')),'..','datos_referencia','referencias.csv');
end
T=readtable(archivo);qr=[T.q1_rad,T.q2_rad,T.q3_rad]';
qdr=[T.qd1_rad_s,T.qd2_rad_s,T.qd3_rad_s]';
d=parametros_dinamicos_robot3r(p,dnom.J0,mp);
x=[qr(:,1);zeros(3,1)];s=struct('z',zeros(3,1),'prev',x(1:3),'vf',zeros(3,1));
N=height(T);Z=zeros(N,28);estado='completa';n=0;
for k=1:N
 [u,s,a]=control_pid_robot3r(x(1:3),qr(:,k),qdr(:,k),s,c,p,dnom,modo);
 Z(k,:)=[T.t_s(k),x',qr(:,k)',a.e',u',a.raw',a.z',a.vf',double(a.sat')];n=k;
 if k==N,break;end
 h=c.Ts/c.nsub;
 for j=1:c.nsub
  k1=planta(x,u,p,d);k2=planta(x+h*k1/2,u,p,d);
  k3=planta(x+h*k2/2,u,p,d);k4=planta(x+h*k3,u,p,d);
  x=x+h*(k1+2*k2+2*k3+k4)/6;
 end
 if any(x(1:3)<p.qmin)||any(x(1:3)>p.qmax)||any(~isfinite(x))
  estado='salida_de_limites_articulares';break;
 end
end
Z=Z(1:n,:);r=struct('datos',Z,'estado',estado,'modo',modo,'mp',mp);
r.rmse_deg=sqrt(mean(Z(:,11:13).^2,1))*180/pi;
r.max_error_deg=max(abs(Z(:,11:13)),[],1)*180/pi;
r.pico_torque_Nm=max(abs(Z(:,14:16)),[],1);
r.saturacion_porcentaje=100*mean(Z(:,26:28),1);
r.integral_tau2=trapz(Z(:,1),Z(:,14:16).^2,1);
end

function dx=planta(x,u,p,d)
[M,v,G]=barras_analitico_robot3r(x(1:3),x(4:6),p,d);
dx=[x(4:6);M\(u-v-G)];
end
