clear;clc;
for idx={[1 2 3],[1 2]}
 m=disenar_paso8(linealizar_paso8(idx{1}));A=m.A;B=m.B;C=m.C;nx=size(A,1);n=m.n;
 assert(rank(ctrb(A,B))==nx&&rank(obsv(A,C))==nx);
 assert(max(real(eig(A-B*m.F)))<0&&max(real(eig(A-m.L*C)))<0);
 assert(max(abs(m.polos_lqg_d))<1);
 R1=A'*m.P+m.P*A-m.P*B*(m.R\(B'*m.P))+m.Q;
 assert(norm(R1,'fro')/norm(m.Q,'fro')<1e-8);
 assert(norm(-C*((A-B*m.F)\B)*m.N-eye(n),'fro')<1e-10);
 assert(norm(C*((eye(nx)-m.Ad+m.Bd*m.Fd)\m.Bd)*m.Nd-eye(n),'fro')<1e-10);
 fprintf('%d GDL: controlabilidad, observabilidad, polos, CARE y prefiltros correctos.\n',n);
end
disp('Pruebas matematicas; no identificacion de la planta real.');
