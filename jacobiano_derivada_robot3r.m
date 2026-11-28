function [Jvd,Jwd]=jacobiano_derivada_robot3r(q,qd,p)
% Derivadas temporales de los Jacobianos, expresados en la base.
q=q(:);qd=qd(:);
assert(numel(qd)==3&&isreal(qd)&&all(isfinite(qd)));
[Jv,~,~,m]=jacobiano_robot3r(q,p);
v=Jv*qd;c=cos(q(1));s=sin(q(1));b=q(2)+q(3);bd=qd(2)+qd(3);
rd=-m.zeta*qd(2)-p.LT*sin(b)*qd(3);
zd=m.rho*qd(2)+p.LT*cos(b)*qd(3);
Jvd=[-v(2),s*qd(1)*m.zeta-c*zd, ...
             s*qd(1)*p.LT*sin(b)-c*p.LT*cos(b)*bd; ...
      v(1),-c*qd(1)*m.zeta-s*zd, ...
            -c*qd(1)*p.LT*sin(b)-s*p.LT*cos(b)*bd; ...
      0,rd,-p.LT*sin(b)*bd];
Jwd=[0,c*qd(1),c*qd(1);0,s*qd(1),s*qd(1);0,0,0];
end
