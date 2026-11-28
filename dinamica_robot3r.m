function [M,C,G,aux]=dinamica_robot3r(q,qd,p,d)
% Modelo general: M*qdd+C*qd+G+Bv*qd=tau, sin fuerza externa adicional.
% d debe validarse al construirlo; no se requiere Symbolic Math Toolbox.
assert(isreal(q)&&numel(q)==3&&all(isfinite(q(:))));
assert(isreal(qd)&&numel(qd)==3&&all(isfinite(qd(:))));
q=q(:);qd=qd(:);[M,G,aux]=inercia_gravedad_robot3r(q,p,d);
% Derivada por paso complejo; la rutina interna evita transpuestas conjugadas.
h=1e-20;dM=zeros(3,3,3);
for k=1:3
    qc=q;qc(k)=qc(k)+1i*h;
    Mc=inercia_gravedad_robot3r(qc,p,d);dM(:,:,k)=imag(Mc)/h;
end
C=zeros(3);
for i=1:3
 for j=1:3
  for k=1:3
   C(i,j)=C(i,j)+0.5*(dM(i,j,k)+dM(i,k,j)-dM(k,j,i))*qd(k);
  end
 end
end
aux.dM=dM;aux.v=C*qd;aux.K=0.5*qd.'*M*qd;
aux.Etotal=aux.K+aux.U;aux.friccion=d.Bv*qd;
aux.Mdot=zeros(3);
for k=1:3,aux.Mdot=aux.Mdot+dM(:,:,k)*qd(k);end
end
