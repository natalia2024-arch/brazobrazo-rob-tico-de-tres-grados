function r=evaluar_paso6(p,J0,archivo)
% Calcula torques ideales sobre la referencia original del Paso 5.
% Tres ensayos de carga CONSTANTE: 0, 60 y 80 g supuestos en PT.
if nargin<3
 archivo=fullfile(fileparts(mfilename('fullpath')),'..','datos_referencia','referencias.csv');
end
T=readtable(archivo);
r.t=T.t_s';r.q=[T.q1_rad,T.q2_rad,T.q3_rad]';
r.qd=[T.qd1_rad_s,T.qd2_rad_s,T.qd3_rad_s]';
r.qdd=[T.qdd1_rad_s2,T.qdd2_rad_s2,T.qdd3_rad_s2]';
r.garra=T.garra_ref';r.cargas=[0,0.060,0.080];r.J0=J0;
N=numel(r.t);r.tau=zeros(3,N,3);r.tauM=r.tau;r.tauC=r.tau;r.tauG=r.tau;
r.K=zeros(3,N);r.U=r.K;r.E=r.K;r.potencia=r.K;
for c=1:3
 d=parametros_dinamicos_robot3r(p,J0,r.cargas(c));validar_dinamica_robot3r(d);
 for k=1:N
  [tau,a]=torque_inverso_robot3r(r.q(:,k),r.qd(:,k),r.qdd(:,k),p,d);
  [M,~,geo]=inercia_gravedad_robot3r(r.q(:,k),p,d);
  r.tau(:,k,c)=tau;r.tauM(:,k,c)=a.inercia;r.tauC(:,k,c)=a.velocidad;r.tauG(:,k,c)=a.gravedad;
  r.K(c,k)=0.5*r.qd(:,k).'*M*r.qd(:,k);r.U(c,k)=geo.U;
  r.E(c,k)=r.K(c,k)+r.U(c,k);r.potencia(c,k)=tau.'*r.qd(:,k);
 end
end
r.picos=squeeze(max(abs(r.tau),[],2)); % Filas articulaciones; columnas carga.
r.trabajo=zeros(3,1);
for c=1:3,r.trabajo(c)=trapz(r.t,r.potencia(c,:));end
end
