function r=simular_paso8(m,tipo,escenario,lineal,ruido,mp)
% Planta 3R, ZOH de torque. El filtro recibe la orden SATURADA conocida.
assert(m.n==3);if nargin<6,mp=.06;end
[p,dnom,c]=configurar_paso7();d=parametros_dinamicos_robot3r(p,dnom.J0,mp);
base=fullfile(fileparts(mfilename('fullpath')),'..','datos_referencia');
T=readtable(fullfile(base,'referencias.csv'));E=readmatrix(fullfile(base,'ruidos.csv'));
qb=[0;45;-90]*pi/180;xb=[qb;zeros(3,1)];
if strcmp(escenario,'tray')
 t=T.t_s;qr=[T.q1_rad,T.q2_rad,T.q3_rad]';qdr=[T.qd1_rad_s,T.qd2_rad_s,T.qd3_rad_s]';x=xb;
else
 t=(0:800)'*m.Ts;qr=repmat(qb,1,numel(t));qdr=zeros(3,numel(t));
 x=xb+[3;-3;2;0;0;0]*pi/180;
end
xh=zeros(6,1);s=struct('z',zeros(3,1),'prev',x(1:3),'vf',zeros(3,1));
N=numel(t);Z=zeros(N,28);lim=[.3;3;.6];estado='completa';
for k=1:N
 y=x(1:3);if ruido,y=y+E(k,2:4)';end
 dr=qr(:,k)-qb;
 if strcmp(tipo,'LQR')
  raw=m.G-m.Fd*(x-xb)+m.Nd*dr;u=min(max(raw,-lim),lim);estimate=x;
 elseif strcmp(tipo,'LQG')
  raw=m.G-m.Fd*xh+m.Nd*dr;u=min(max(raw,-lim),lim);estimate=xb+xh;
 else
  [u,s,a]=control_pid_robot3r(y,qr(:,k),qdr(:,k),s,c,p,dnom,'PID_G');
  raw=a.raw;estimate=[y;a.vf];
 end
 Z(k,:)=[t(k),x',estimate',qr(:,k)',(qr(:,k)-x(1:3))',u',double(abs(raw-u)>1e-12)',y'];
 if k==N,break;end
 xn=m.Ad*xh+m.Bd*(u-m.G)+m.Ld*(y-qb-m.C*xh);
 if lineal,x=xb+m.Ad*(x-xb)+m.Bd*(u-m.G);
 else
  h=m.Ts/2;
  for j=1:2
   k1=planta(x,u,p,d);k2=planta(x+h*k1/2,u,p,d);
   k3=planta(x+h*k2/2,u,p,d);k4=planta(x+h*k3,u,p,d);
   x=x+h*(k1+2*k2+2*k3+k4)/6;
  end
 end
 if ruido,x=x+E(k,5:10)';end
 xh=xn;
 if any(x(1:3)<p.qmin)||any(x(1:3)>p.qmax)||any(~isfinite(x))
  estado='fuera_de_limites';Z=Z(1:k,:);break;
 end
end
r=struct('datos',Z,'estado',estado,'tipo',tipo,'escenario',escenario,'mp',mp);
r.rmse_deg=sqrt(mean(Z(:,17:19).^2,1))*180/pi;
r.max_error_deg=max(abs(Z(:,17:19)),[],1)*180/pi;
r.pico_torque_Nm=max(abs(Z(:,20:22)),[],1);
r.saturacion_pct=100*mean(Z(:,23:25),1);
end

function dx=planta(x,u,p,d)
[M,v,G]=barras_analitico_robot3r(x(1:3),x(4:6),p,d);
dx=[x(4:6);M\(u-v-G)];
end
