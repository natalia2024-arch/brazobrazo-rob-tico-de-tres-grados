function [T,info]=duracion_quintica(qi,qf,vmax,amax,Ts,Tmin)
% Duracion sincronizada con cotas EXACTAS de velocidad y aceleracion
% para el perfil 10*u^3-15*u^4+6*u^5, reposo a reposo.
if nargin<6,Tmin=0.5;end
qi=qi(:);qf=qf(:);vmax=vmax(:);amax=amax(:);
assert(numel(qi)==3&&numel(qf)==3&&all(isfinite([qi;qf])));
assert(numel(vmax)==3&&numel(amax)==3&&all(isfinite([vmax;amax])) ...
       &&all(vmax>0)&&all(amax>0));
assert(isscalar(Ts)&&Ts>0&&isfinite(Ts)&&isscalar(Tmin)&&Tmin>0&&isfinite(Tmin));
d=abs(qf-qi);
Tv=max((15/8)*d./vmax);
Ta=max(sqrt((10/sqrt(3))*d./amax));
Treq=max([Tmin,Tv,Ta]);
% Tolerancia solo para quitar errores de redondeo en un numero entero de ticks.
N=max(1,ceil(Treq/Ts-1e-10));T=N*Ts;
assert(T>=Treq-1e-10);
info=struct('ticks',N,'T_vel',Tv,'T_acel',Ta,'T_req',Treq, ...
    'pico_vel',(15/8)*d/T,'pico_acel',(10/sqrt(3))*d/T^2);
assert(all(info.pico_vel<=vmax*(1+1e-10))&&all(info.pico_acel<=amax*(1+1e-10)));
end
