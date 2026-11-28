function tr=planificar_paso5(p,cfg)
% Plan ilustrativo con referencias q, qd y qdd; no controla hardware.
if nargin<2,cfg=configurar_paso5(p);end
Q=zeros(3,8);errIK=zeros(1,8);qref=cfg.Qsemilla(:,1);
for k=1:8
    op=struct('qref',qref,'Rd',cfg.R(:,:,k));
    [sol,inf]=ik_robot3r(cfg.P(:,k),p,op);
    assert(~isempty(sol),['Punto sin solucion compatible: ',cfg.nombres{k},' (',inf.estado,')']);
    Q(:,k)=sol(:,1);qref=Q(:,k);
    [T,~]=fk_robot3r(Q(:,k),p);errIK(k)=norm(T(1:3,4)-cfg.P(:,k));
end
% [origen destino garra_ref]: 0 solicita apertura, 1 solicita cierre.
% Una espera con garra_ref=1 no confirma que exista un objeto sujeto.
tabla=[1 2 0;2 3 0;3 3 1;3 4 1;4 5 1;5 6 1;6 6 0;6 7 0;7 8 0];
nombres={'Aproximacion origen','Descenso origen','Espera cierre', ...
 'Elevacion origen','Traslado','Descenso entrega','Espera apertura','Retirada','Retorno'};
tr.t=[];tr.q=zeros(3,0);tr.qd=tr.q;tr.qdd=tr.q;tr.jerk=tr.q;
tr.fase=[];tr.garra=[];tick=0;
fases=struct('id',{},'nombre',{},'tipo',{},'origen',{},'destino',{}, ...
 'inicio_s',{},'fin_s',{},'duracion_s',{},'garra_ref',{},'pico_vel',{},'pico_acel',{});
for k=1:size(tabla,1)
    i=tabla(k,1);j=tabla(k,2);g=tabla(k,3);esEspera=(i==j);
    if esEspera
        espera=cfg.espera_cierre;if k==7,espera=cfg.espera_apertura;end
        assert(isscalar(espera)&&isfinite(espera)&&espera>0);
        Nt=max(1,ceil(espera/cfg.Ts-1e-10));T=Nt*cfg.Ts;
        pv=zeros(3,1);pa=pv;tipo='espera';
    else
        [T,inf]=duracion_quintica(Q(:,i),Q(:,j),cfg.vmax,cfg.amax,cfg.Ts,cfg.Tmin);
        Nt=inf.ticks;pv=inf.pico_vel;pa=inf.pico_acel;tipo='movimiento';
    end
    local=(0:Nt)*cfg.Ts;
    [q,qd,qdd,jerk]=perfil_quintico(Q(:,i),Q(:,j),T,local);
    % El punto de union se asigna a la fase nueva y aparece una sola vez.
    if k>1
        tr.t(end)=[];tr.q(:,end)=[];tr.qd(:,end)=[];tr.qdd(:,end)=[];
        tr.jerk(:,end)=[];tr.fase(end)=[];tr.garra(end)=[];
    end
    tr.t=[tr.t,(tick+(0:Nt))*cfg.Ts];
    tr.q=[tr.q,q];tr.qd=[tr.qd,qd];tr.qdd=[tr.qdd,qdd];tr.jerk=[tr.jerk,jerk];
    tr.fase=[tr.fase,k*ones(1,Nt+1)];tr.garra=[tr.garra,g*ones(1,Nt+1)];
    fases(k)=struct('id',k,'nombre',nombres{k},'tipo',tipo,'origen',i-1,'destino',j-1, ...
      'inicio_s',tick*cfg.Ts,'fin_s',(tick+Nt)*cfg.Ts,'duracion_s',T, ...
      'garra_ref',g,'pico_vel',pv,'pico_acel',pa);
    tick=tick+Nt;
end
N=numel(tr.t);tr.pos=zeros(3,N);tr.vel=tr.pos;tr.acel=tr.pos;
tr.omega=tr.pos;tr.alpha=tr.pos;tr.sigma_min=zeros(1,N);tr.condicion=tr.sigma_min;
for k=1:N
    [T,~]=fk_robot3r(tr.q(:,k),p);
    [Jv,Jw,~,m]=jacobiano_robot3r(tr.q(:,k),p);
    [Jvd,Jwd]=jacobiano_derivada_robot3r(tr.q(:,k),tr.qd(:,k),p);
    tr.pos(:,k)=T(1:3,4);tr.vel(:,k)=Jv*tr.qd(:,k);
    tr.acel(:,k)=Jv*tr.qdd(:,k)+Jvd*tr.qd(:,k);
    tr.omega(:,k)=Jw*tr.qd(:,k);tr.alpha(:,k)=Jw*tr.qdd(:,k)+Jwd*tr.qd(:,k);
    tr.sigma_min(k)=m.sigma_min;tr.condicion(k)=m.condicion;
end
tr.beta=tr.q(2,:)+tr.q(3,:);tr.cfg=cfg;tr.Qpuntos=Q;tr.Ppuntos=cfg.P;tr.fases=fases;
tr.eventos=struct('t_s',{0,fases(3).inicio_s,fases(7).inicio_s}, ...
                 'accion',{'solicitar_apertura','solicitar_cierre','solicitar_apertura'}, ...
                 'garra_ref',{0,1,0});
tr.resumen=struct('duracion_s',tr.t(end),'muestras',N,'error_IK_max_m',max(errIK), ...
 'pico_vel_rad_s',max(abs(tr.qd),[],2),'pico_acel_rad_s2',max(abs(tr.qdd),[],2), ...
 'altura_min_m',min(tr.pos(3,:)),'sigma_min_m_rad',min(tr.sigma_min), ...
 'condicion_max',max(tr.condicion),'error_beta_rad',max(abs(tr.beta-cfg.beta_ref)));
assert(all(all(tr.q>=p.qmin-1e-9 & tr.q<=p.qmax+1e-9)));
assert(all(tr.resumen.pico_vel_rad_s<=cfg.vmax*(1+1e-9)));
assert(all(tr.resumen.pico_acel_rad_s2<=cfg.amax*(1+1e-9)));
assert(all(isfinite(tr.condicion))&&min(tr.sigma_min)>1e-12);
assert(tr.resumen.error_beta_rad<1e-8,'Se perdio la inclinacion acordada.');
assert(all(diff(tr.t)>0)&&max(abs(diff(tr.t)-cfg.Ts))<1e-10);
end
