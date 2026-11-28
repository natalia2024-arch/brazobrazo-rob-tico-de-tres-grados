function [Jv, Jw, J, info] = jacobiano_robot3r(q,p)
% Jacobiano geometrico del punto terminal; TODO expresado en la base.
% v=Jv*qd [m/s], omega=Jw*qd [rad/s], q y qd en rad y rad/s.
% J=[Jv;Jw] es 6x3. Su condicionamiento no se evalua mezclando unidades.
[T,f]=fk_robot3r(q,p); q=q(:);
c1=cos(q(1)); s1=sin(q(1)); b=q(2)+q(3);
rho=p.a2*cos(q(2))+p.LT*cos(b);
zeta=p.a2*sin(q(2))+p.LT*sin(b);
x=T(1,4); y=T(2,4);
Jv=[-y,-c1*zeta,-c1*p.LT*sin(b); ...
     x,-s1*zeta,-s1*p.LT*sin(b); ...
     0,rho,p.LT*cos(b)];
Jw=[0,s1,s1;0,-c1,-c1;1,0,0];
J=[Jv;Jw];
% Comprobacion independiente por ejes y productos cruzados.
z0=[0;0;1]; z1=f.T01(1:3,3); z2=f.T02(1:3,3);
Jgeo=[cross(z0,f.PT-f.O0),cross(z1,f.PT-f.O1),cross(z2,f.PT-f.E)];
sv=svd(Jv); tol=1e-12;
info.rho=rho; info.zeta=zeta; info.sigma=sv;
info.sigma_min=sv(end); info.rango_posicion=sum(sv>tol);
info.rango_completo=rank(J,tol);
info.det_analitico=-rho*p.a2*p.LT*sin(q(3));
info.manipulabilidad=prod(sv);
info.condicion=Inf;
if sv(end)>tol, info.condicion=sv(1)/sv(end); end
info.singular_posicion=(sv(end)<=tol);
info.error_geometrico=norm(Jv-Jgeo,'fro');
end
