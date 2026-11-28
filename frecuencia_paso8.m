function r=frecuencia_paso8(m,discreto)
% Todas las singularidades (n), no solo canales diagonales.
if nargin<2,discreto=false;end
A=m.A;B=m.B;F=m.F;L=m.L;C=m.C;nx=size(A,1);n=m.n;
if discreto
 A=m.Ad;B=m.Bd;F=m.Fd;L=m.Ld;w=logspace(-2,log10(.99*pi/m.Ts),1800);
else,w=logspace(-2,3,1800);end
Ac=A-B*F-L*C;Z=zeros(numel(w),1+3*n);err=0;
for k=1:numel(w)
 if discreto,s=exp(1i*w(k)*m.Ts);else,s=1i*w(k);end
 G=C*((s*eye(nx)-A)\B);K=F*((s*eye(nx)-Ac)\L);
 loop=G*K;S=(eye(n)+loop)\eye(n);T=loop*S;
 Z(k,:)=[w(k),svd(loop)',svd(S)',svd(T)'];err=max(err,norm(S+T-eye(n),'fro'));
end
r=struct('datos',Z,'Ms',max(Z(:,2+n)),'Mt',max(Z(:,2+2*n)),'residuo',err);
figure('Name','Valores singulares Gn K, S y T');
titulos={'Lazo abierto Gn K','Sensibilidad S','Complementaria T'};
for j=1:3
 subplot(3,1,j);semilogx(w,20*log10(max(Z(:,2+(j-1)*n:1+j*n),1e-15)));grid on;
 title(titulos{j});ylabel('Magnitud [dB]');
end
xlabel('Frecuencia [rad/s]');
end
