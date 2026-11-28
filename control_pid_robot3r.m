function [u,s,a]=control_pid_robot3r(q,qr,qdr,s,c,p,d,modo)
% Control muestreado. Estado s: z,prev,vf. Entrada/salida en SI.
% Derivada por diferencia filtrada de la medicion + qdr de referencia.
q=q(:);qr=qr(:);qdr=qdr(:);e=qr-q;
al=exp(-c.Ts/c.tf);s.vf=al*s.vf+(1-al)*(q-s.prev)/c.Ts;
kd=c.Kd;if strcmp(modo,'PI_G'),kd=zeros(3,1);end
G=zeros(3,1);
if ~strcmp(modo,'PID'),[~,~,G]=barras_analitico_robot3r(q,zeros(3,1),p,d);end
raw=c.Kp.*e+c.Ki.*s.z+kd.*(qdr-s.vf)+G;
u=min(max(raw,-c.lim),c.lim);
a=struct('e',e,'raw',raw,'z',s.z,'vf',s.vf,'sat',abs(u-raw)>1e-12);
% Anti-windup por seguimiento del torque saturado, incluye el termino G.
s.z=s.z+c.Ts*(e+(u-raw)./(c.Ki*c.Tt));s.prev=q;
end
