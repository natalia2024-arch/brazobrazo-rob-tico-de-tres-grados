function m=disenar_paso8(m)
% Requiere Control System Toolbox. Matrices continuas y discretas distintas.
A=m.A;B=m.B;C=m.C;n=m.n;nx=2*n;m.Ts=.01;
m.Q=diag([ones(n,1)/(5*pi/180)^2;ones(n,1)/(30*pi/180)^2]);
umax=[.15;.50;.15];m.R=diag(1./umax(m.idx).^2);
sw=[.005;.020;.005];m.W=diag(sw(m.idx).^2);
m.Rv=eye(n)*(.10*pi/180)^2;m.Vc=m.Ts*m.Rv;
[m.F,m.P]=lqr(A,B,m.Q,m.R);
% Dualidad: esta CARE es la del filtro Kalman-Bucy.
[Lt,m.Pe]=lqr(A',C',B*m.W*B',m.Vc);m.L=Lt';
m.N=-(C*((A-B*m.F)\B))\eye(n);
Z=expm([A,B;zeros(n,nx+n)]*m.Ts);m.Ad=Z(1:nx,1:nx);m.Bd=Z(1:nx,nx+1:end);
V=expm([A,B*m.W*B';zeros(nx),-A']*m.Ts);
m.Qw=V(1:nx,nx+1:end)*m.Ad';m.Qw=(m.Qw+m.Qw')/2;
[m.Fd,m.Pd]=dlqr(m.Ad,m.Bd,m.Ts*m.Q,m.Ts*m.R);
% Ped es covarianza A PRIORI; Ld es ganancia del PREDICTOR, no la correctora.
m.Ped=dare(m.Ad',C',m.Qw,m.Rv);
m.Ld=(m.Ad*m.Ped*C')/(C*m.Ped*C'+m.Rv);
m.Nd=(C*((eye(nx)-m.Ad+m.Bd*m.Fd)\m.Bd))\eye(n);
m.polos_lqr=eig(A-B*m.F);m.polos_obs=eig(A-m.L*C);
m.polos_lqg_d=eig([m.Ad,-m.Bd*m.Fd;m.Ld*C,m.Ad-m.Bd*m.Fd-m.Ld*C]);
end
