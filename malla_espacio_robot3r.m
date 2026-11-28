function datos=malla_espacio_robot3r(p,n)
% Muestra el espacio GEOMETRICO con los limites provisionales del modelo.
% No comprueba colisiones ni acredita un volumen de trabajo seguro.
% n=[n_base n_hombro n_codo]; predeterminado 61*61*81=301401 posturas.
if nargin<2, n=[61,61,81]; end
assert(numel(n)==3&&all(isfinite(n))&&all(n>=2)&&all(n==floor(n)));
v=cell(1,3);
for i=1:3, v{i}=linspace(p.qmin(i),p.qmax(i),n(i)); end
[q1,q2,q3]=ndgrid(v{1},v{2},v{3});
rho=p.a2.*cos(q2)+p.LT.*cos(q2+q3);
zeta=p.a2.*sin(q2)+p.LT.*sin(q2+q3);
x=rho.*cos(q1)+p.d.*sin(q1);
y=rho.*sin(q1)-p.d.*cos(q1);
z=p.h+zeta;
datos.P=[x(:)';y(:)';z(:)'];
datos.Q=[q1(:)';q2(:)';q3(:)'];
datos.n=n; datos.v=v; datos.total=numel(x);
datos.extremos_malla=[min(datos.P,[],2),max(datos.P,[],2)];
datos.indice_z_no_negativo=(datos.P(3,:)>=0); % Solo filtro del punto terminal.
[q2p,q3p]=ndgrid(v{2},v{3});
rp=p.a2*cos(q2p)+p.LT*cos(q2p+q3p);
zp=p.a2*sin(q2p)+p.LT*sin(q2p+q3p);
sm=zeros(size(rp)); kap=sm; mani=sm;
% Los valores singulares de Jv no dependen de q1; se usa q1=0.
for k=1:numel(rp)
    b=q2p(k)+q3p(k);
    J0=[p.d,-zp(k),-p.LT*sin(b);rp(k),0,0;0,rp(k),p.LT*cos(b)];
    s=svd(J0); sm(k)=s(end); mani(k)=prod(s);
    if s(end)<=1e-12, kap(k)=Inf; else, kap(k)=s(1)/s(end); end
end
datos.plano=struct('q2',q2p,'q3',q3p,'rho',rp,'zeta',zp, ...
    'sigma_min',sm,'condicion',kap,'manipulabilidad',mani);
end
