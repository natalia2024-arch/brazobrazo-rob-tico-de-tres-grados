% Pruebas algebraicas y numericas; no validacion experimental.
clear;clc;rng(20261128,'twister');
signos=[1 1;1 -1;-1 1;-1 -1];n=0;
em=0;ev=0;eg=0;eskew=0;efd=0;eEL=0;emin=Inf;dt=1e-6;
for es3d=[false,true]
 for s=1:4
  p=parametros_robot3r(signos(s,1),signos(s,2),es3d);
  for j=1:250
   mp=[0,.06,.08];mp=mp(1+mod(j,3));
   d=parametros_dinamicos_robot3r(p,5e-4,mp);
   q=p.qmin+(p.qmax-p.qmin).*rand(3,1);qd=randn(3,1);qdd=randn(3,1);
   [M,C,G,a]=dinamica_robot3r(q,qd,p,d);
   [Ma,va,Ga]=barras_analitico_robot3r(q,qd,p,d);
   em=max(em,norm(M-Ma,'fro'));ev=max(ev,norm(C*qd-va));eg=max(eg,norm(G-Ga));
   emin=min(emin,min(eig(M)));assert(norm(M-M.','fro')<1e-12);
   S=a.Mdot-2*C;eskew=max(eskew,norm(S+S.','fro'));
   % Gradiente independiente de la energia potencial.
   Gfd=zeros(3,1);dT=zeros(3,1);
   for k=1:3
    dq=zeros(3,1);dq(k)=dt;
    [Mp,~,ap]=inercia_gravedad_robot3r(q+dq,p,d);
    [Mm,~,am]=inercia_gravedad_robot3r(q-dq,p,d);
    Gfd(k)=(ap.U-am.U)/(2*dt);
    dT(k)=0.5*qd.'*(Mp-Mm)*qd/(2*dt);
   end
   eg=max(eg,norm(G-Gfd));
   % Euler-Lagrange por diferencias: d(M*qd)/dt - dK/dq + dU/dq.
   qp=q+dt*qd+0.5*dt^2*qdd;qm=q-dt*qd+0.5*dt^2*qdd;
   Mp=inercia_gravedad_robot3r(qp,p,d);Mm=inercia_gravedad_robot3r(qm,p,d);
   tauFD=(Mp*(qd+dt*qdd)-Mm*(qd-dt*qdd))/(2*dt)-dT+Gfd;
   tau=M*qdd+C*qd+G;eEL=max(eEL,norm(tau-tauFD));
   dx=robot3r_estado(0,[q;qd],tau,p,d);efd=max(efd,norm(dx(4:6)-qdd));n=n+1;
  end
 end
end
assert(em<1e-12&&ev<1e-10&&eg<1e-7&&eskew<1e-12&&efd<1e-9&&eEL<1e-7&&emin>0);
fprintf('%d posturas: expresion cerrada, simetria, M positiva, gravedad y Lagrange comprobados.\n',n);
fprintf('Errores M %.3e, v %.3e, G %.3e, skew %.3e, inversa/directa %.3e, EL %.3e.\n', ...
        em,ev,eg,eskew,efd,eEL);
fprintf('Menor autovalor de M en la muestra: %.6e kg*m^2.\n',emin);
