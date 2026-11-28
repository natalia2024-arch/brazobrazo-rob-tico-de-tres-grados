function [Q, info] = ik_robot3r(pos, p, opts)
% Cinematica inversa de POSICION del modelo propuesto del Paso 2.
% pos=[x;y;z] en m; Q es 3xN, cada columna una solucion en rad.
% No envia comandos al robot. No comprueba colisiones.
% opts.qref: postura actual/de referencia (rad), para ordenar soluciones.
% opts.aplicar_limites: true por defecto, usa p.qmin y p.qmax.
% opts.Rd: orientacion deseada 3x3 opcional; filtra las soluciones.
% Las ramas geometricas (modulo 2*pi) se guardan en info.candidatas.
if nargin<3, opts=struct(); end
if ~isfield(opts,'qref'), opts.qref=zeros(3,1); end
if ~isfield(opts,'aplicar_limites'), opts.aplicar_limites=true; end
if ~isfield(opts,'tol_pos'), opts.tol_pos=1e-9; end
if ~isfield(opts,'tol_rot'), opts.tol_rot=1e-6; end
assert(isnumeric(pos)&&isreal(pos)&&numel(pos)==3&&all(isfinite(pos(:))), ...
       'pos debe ser un vector real finito de tres elementos, en metros.');
assert(isnumeric(opts.qref)&&isreal(opts.qref)&&numel(opts.qref)==3 ...
       &&all(isfinite(opts.qref(:))),'qref debe tener tres angulos finitos.');
assert(isscalar(opts.tol_pos)&&opts.tol_pos>0&&isfinite(opts.tol_pos));
assert(isscalar(opts.tol_rot)&&opts.tol_rot>0&&isfinite(opts.tol_rot));
assert(all(isfinite([p.a2,p.LT,p.h,p.d]))&&p.a2>0&&p.LT>0);
assert(numel(p.qmin)==3&&numel(p.qmax)==3 ...
       &&all(isfinite([p.qmin(:);p.qmax(:)]))&&all(p.qmin(:)<=p.qmax(:)));
pos=pos(:); qref=opts.qref(:); Q=zeros(3,0);
usarR=isfield(opts,'Rd')&&~isempty(opts.Rd);
if usarR
    assert(isequal(size(opts.Rd),[3 3])&&isreal(opts.Rd) ...
       &&all(isfinite(opts.Rd(:)))&&norm(opts.Rd'*opts.Rd-eye(3),'fro')<1e-8 ...
       &&abs(det(opts.Rd)-1)<1e-8,'Rd debe ser una matriz de SO(3).');
end
info=struct('estado','','candidatas',zeros(3,0),'rechazos_limites',0, ...
    'rechazos_orientacion',0,'base_libre',false,'errores_pos',[], ...
    'errores_rot',[],'costes',[],'rho',[],'cos_q3',NaN);
x=pos(1); y=pos(2); zz=pos(3)-p.h; r=hypot(x,y);
tolL=1e-10; tolA=1e-9; tolC=1e-10;
if r<abs(p.d)-tolL
    info.estado='fuera_alcance_radial'; return;
end
rhoAbs=sqrt(max(0,(r-abs(p.d))*(r+abs(p.d))));
c3=(rhoAbs^2+zz^2-p.a2^2-p.LT^2)/(2*p.a2*p.LT);
info.cos_q3=c3;
if abs(c3)>1+tolC
    info.estado='fuera_alcance_longitudes'; return;
end
c3=max(-1,min(1,c3)); % Solo corrige redondeo tras comprobar alcance.
if 1-abs(c3)<32*eps
    c3=sign(c3); % En la frontera exacta evita duplicados por redondeo.
end
if hypot(rhoAbs,zz)<tolL && abs(p.a2-p.LT)<tolL
    % No ocurre con las longitudes de este robot (a2 ~= LT).
    info.estado='familia_hombro_no_enumerada'; return;
end
if rhoAbs<tolL, rhos=0; else, rhos=[rhoAbs,-rhoAbs]; end
sAbs=sqrt(max(0,1-c3^2));
if sAbs<1e-9
    codos=atan2(0,c3);
else
    codos=[atan2(sAbs,c3),atan2(-sAbs,c3)];
end
info.base_libre=(r<tolL && abs(p.d)<tolL);
for rho=rhos
    if info.base_libre
        if usarR
            q1=atan2(-opts.Rd(1,2),opts.Rd(2,2));
        elseif opts.aplicar_limites
            q1=min(p.qmax(1),max(p.qmin(1),qref(1)));
        else
            q1=qref(1);
        end
    else
        q1=atan2(y,x)+atan2(p.d,rho);
    end
    for q3=codos
        q2=atan2(zz,rho)-atan2(p.LT*sin(q3),p.a2+p.LT*cos(q3));
        q=principal([q1;q2;q3]);
        if ~contiene_modulo(info.candidatas,q,1e-8)
            info.candidatas(:,end+1)=q;
            info.rho(end+1)=rho;
        end
    end
end
for j=1:size(info.candidatas,2)
    q=info.candidatas(:,j);
    if opts.aplicar_limites
        grupos=cell(3,1);
        for i=1:3
            k0=ceil((p.qmin(i)-q(i)-tolA)/(2*pi));
            k1=floor((p.qmax(i)-q(i)+tolA)/(2*pi));
            grupos{i}=q(i)+2*pi*(k0:k1);
        end
        if any(cellfun(@isempty,grupos))
            info.rechazos_limites=info.rechazos_limites+1; continue;
        end
        [u,v,w]=ndgrid(grupos{1},grupos{2},grupos{3});
        equivalentes=[u(:)';v(:)';w(:)'];
    else
        equivalentes=q;
    end
    for k=1:size(equivalentes,2)
        qe=equivalentes(:,k); [T,~]=fk_robot3r(qe,p);
        ep=norm(T(1:3,4)-pos); er=NaN;
        if ep>opts.tol_pos
            error('La solucion no pasa la comprobacion directa. Revise parametros/tolerancia.');
        end
        if usarR
            cc=(trace(T(1:3,1:3)'*opts.Rd)-1)/2;
            er=acos(max(-1,min(1,cc)));
            if er>opts.tol_rot
                info.rechazos_orientacion=info.rechazos_orientacion+1; continue;
            end
        end
        if isempty(Q)||all(sqrt(sum((Q-qe).^2,1))>1e-8)
            Q(:,end+1)=qe;
            info.errores_pos(end+1)=ep;
            info.errores_rot(end+1)=er;
        end
    end
end
if isempty(Q)
    info.estado='sin_solucion_tras_restricciones';
else
    info.costes=sum((Q-qref).^2,1);
    [info.costes,orden]=sort(info.costes);
    Q=Q(:,orden);
    info.errores_pos=info.errores_pos(orden);
    info.errores_rot=info.errores_rot(orden);
    info.estado='ok';
    if info.base_libre, info.estado='ok_representantes_base_libre'; end
end
end

function q=principal(q)
q=atan2(sin(q),cos(q));
end

function si=contiene_modulo(Q,q,tol)
if isempty(Q), si=false; return; end
d=atan2(sin(Q-q),cos(Q-q));
si=any(sqrt(sum(d.^2,1))<tol);
end
