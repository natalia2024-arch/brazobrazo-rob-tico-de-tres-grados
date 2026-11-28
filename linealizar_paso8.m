function m=linealizar_paso8(idx)
% idx=[1 2 3] principal; idx=[1 2] mantiene q3 fijo (restriccion ideal).
if nargin<1,idx=[1 2 3];end
[p,d,~]=configurar_paso7();qb=[0;45;-90]*pi/180;
[M,~,G]=barras_analitico_robot3r(qb,zeros(3,1),p,d);
H=zeros(3);h=1e-20;
for k=1:3
 qc=complex(qb);qc(k)=qc(k)+1i*h;
 [~,~,Gc]=barras_analitico_robot3r(qc,zeros(3,1),p,d);H(:,k)=imag(Gc)/h;
end
% Reducir M antes de invertir: no recortar B de la planta libre 3R.
Mr=M(idx,idx);Hr=H(idx,idx);n=numel(idx);
m.A=[zeros(n),eye(n);-Mr\Hr,zeros(n)];
m.B=[zeros(n);Mr\eye(n)];m.C=[eye(n),zeros(n)];m.D=zeros(n);
m.M=Mr;m.H=Hr;m.G=G(idx);m.idx=idx;m.n=n;m.qb=qb(idx);
end
