function [t,y]=extraer_robot_s9(salida,nombre)
% Normaliza logs timeseries tanto NxW como Wx1xN a una matriz NxW.
s=salida.get(nombre);
assert(isa(s,'timeseries'),'El log %s no es timeseries.',nombre);
t=s.Time(:);a=s.Data;N=numel(t);
if size(a,1)==N
 y=reshape(a,N,[]);
else
 n=ndims(a);assert(size(a,n)==N,'Dimension temporal inesperada en %s.',nombre);
 y=reshape(permute(a,[n,1:n-1]),N,[]);
end
assert(size(y,1)==N&&all(isfinite(y(:))),'Log invalido/no finito: %s.',nombre);
end
