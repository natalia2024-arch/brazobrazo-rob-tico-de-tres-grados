function dx=robot3r_estado(t,x,tau,p,d)
% Planta no lineal para futuras simulaciones de control.
% x=[q;qd], tau ARTICULAR N*m, dx=[qd;qdd]. No usa inv(M).
assert(numel(x)==6&&isreal(x)&&all(isfinite(x(:))));
x=x(:);q=x(1:3);qd=x(4:6);
if isa(tau,'function_handle'),u=tau(t,x);else,u=tau;end
assert(numel(u)==3&&isreal(u)&&all(isfinite(u(:))));
[M,C,G]=dinamica_robot3r(q,qd,p,d);
qdd=M\(u(:)-C*qd-G-d.Bv*qd);
dx=[qd;qdd];
end
