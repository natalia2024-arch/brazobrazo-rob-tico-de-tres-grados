function [qd,info]=velocidad_inversa_robot3r(q,v,p,lambda)
% Inversa diferencial de POSICION, ejemplo de calculo; no manda al robot.
% lambda=0: pseudoinversa SVD. lambda>0: minimos cuadrados amortiguados.
% v en m/s, lambda en m/rad, qd en rad/s.
if nargin<4, lambda=0; end
assert(numel(v)==3&&isreal(v)&&all(isfinite(v(:))));
assert(isscalar(lambda)&&isfinite(lambda)&&lambda>=0);
[Jv,~,~,j]=jacobiano_robot3r(q,p); v=v(:);
if lambda==0
    qd=pinv(Jv,1e-12)*v;
else
    qd=Jv'*((Jv*Jv'+lambda^2*eye(3))\v);
end
info.v_obtenida=Jv*qd;
info.error_velocidad=norm(info.v_obtenida-v);
info.norma_qd=norm(qd); info.lambda=lambda; info.jacobiano=j;
end
