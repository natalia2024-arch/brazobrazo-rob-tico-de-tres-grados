function [q,qd,qdd,qjerk]=perfil_quintico(qi,qf,T,t)
% Trayectoria sincronizada, reposo a reposo, unidades rad y segundos.
qi=qi(:);qf=qf(:);t=t(:)';
assert(numel(qi)==3&&numel(qf)==3&&all(isfinite([qi;qf])));
assert(isscalar(T)&&isfinite(T)&&T>0&&all(isfinite(t)));
assert(all(t>=-1e-10)&all(t<=T+1e-10),'Tiempo fuera del tramo.');
u=max(0,min(1,t/T));
s=10*u.^3-15*u.^4+6*u.^5;
sd=(30*u.^2-60*u.^3+30*u.^4)/T;
sdd=(60*u-180*u.^2+120*u.^3)/T^2;
sddd=(60-360*u+360*u.^2)/T^3;
d=qf-qi;q=qi+d*s;qd=d*sd;qdd=d*sdd;qjerk=d*sddd;
end
