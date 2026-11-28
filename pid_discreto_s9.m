function [tau,siguiente]=pid_discreto_s9(qr,qdr,y,estado,p)
%#codegen
% p=[Ts;tf;Tt;Kp(3);Ki(3);Kd(3);lim(3);Pgrav;Qgrav].
% El estado discreto esta en un Unit Delay EXTERNO, no en persistent.
qr=qr(:);qdr=qdr(:);y=y(:);estado=estado(:);p=p(:);
Ts=p(1);tf=p(2);Tt=p(3);kp=p(4:6);ki=p(7:9);kd=p(10:12);
lim=p(13:15);P=p(16);Q=p(17);
z=estado(1:3);prev=estado(4:6);vf=estado(7:9);
al=exp(-Ts/tf);vf=al*vf+(1-al)*(y-prev)/Ts;e=qr-y;
G=[0;P*cos(y(2))+Q*cos(y(2)+y(3));Q*cos(y(2)+y(3))];
raw=kp.*e+ki.*z+kd.*(qdr-vf)+G;
tau=min(max(raw,-lim),lim);
zn=z+Ts*(e+(tau-raw)./(ki*Tt));
siguiente=zeros(9,1);siguiente(1:3)=zn;
siguiente(4:6)=y;siguiente(7:9)=vf;
end
