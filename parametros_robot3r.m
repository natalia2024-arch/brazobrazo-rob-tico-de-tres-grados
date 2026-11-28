function p = parametros_robot3r(s38, s32, longitud180_es_3d)
% Modelo geometrico propuesto; unidades internas: m y rad.
% s38 y s32 son signos +/-1 respecto al eje z1, NO respecto a y0.
% Deben elegirse explicitamente: no hay un signo fisico confirmado.
% longitud180_es_3d=false: a2=0.180 m como proyeccion (Paso 1).
% longitud180_es_3d=true: a2=sqrt(0.180^2-0.032^2).
if nargin < 2
    error('Indique los signos: parametros_robot3r(1,-1), por ejemplo.');
end
if nargin < 3, longitud180_es_3d = false; end
assert(isscalar(s38) && any(s38 == [-1 1]), 's38 debe ser +1 o -1.');
assert(isscalar(s32) && any(s32 == [-1 1]), 's32 debe ser +1 o -1.');
p.h = 0.0982;              % Altura de hombro adoptada, por verificar
p.b38 = 0.038;
p.b32 = 0.032;
p.delta38 = s38*p.b38;
p.delta32 = s32*p.b32;
p.d = p.delta38 + p.delta32;
p.longitud180_es_3d = logical(longitud180_es_3d);
if p.longitud180_es_3d
    p.a2 = sqrt(0.180^2-p.b32^2);
else
    p.a2 = 0.180;
end
p.LT = 0.181065;           % Codo a referencia terminal del CAD
p.qmin = [-150; -67.5; -135]*pi/180; % Limites de simulacion supuestos
p.qmax = [150; 67.5; 135]*pi/180;
end
