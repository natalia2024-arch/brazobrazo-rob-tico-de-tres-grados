function cfg=configurar_paso5(p)
% Todos los puntos, tiempos de espera y limites de tasa son ILUSTRATIVOS.
% No son mediciones del puesto ni prestaciones identificadas del motor.
cfg.Ts=0.01;
cfg.vmax=[15;10;10]*pi/180;   % rad/s, limites de diseno para simular
cfg.amax=[30;20;20]*pi/180;   % rad/s^2, limites de diseno para simular
cfg.Tmin=0.5;
cfg.espera_cierre=1.0; cfg.espera_apertura=1.0;
cfg.Qsemilla=[0 -35 -35 -35 35 35 35 0; ...
             45 45 20 45 45 20 45 45; ...
            -90 -90 -65 -90 -90 -65 -90 -90]*pi/180;
cfg.nombres={'P0 Reposo','P1 Aproximacion origen','P2 Recogida', ...
             'P3 Elevacion origen','P4 Traslado','P5 Entrega', ...
             'P6 Retirada','P7 Retorno'};
cfg.P=zeros(3,8);cfg.R=zeros(3,3,8);
for k=1:8
    [T,~]=fk_robot3r(cfg.Qsemilla(:,k),p);
    cfg.P(:,k)=T(1:3,4);cfg.R(:,:,k)=T(1:3,1:3);
end
cfg.beta_ref=-45*pi/180;
% El centro real de agarre y los lugares de las estaciones no se han medido.
% Qsemilla genera objetivos geometricamente compatibles con el modelo.
end
