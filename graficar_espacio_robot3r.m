function graficar_espacio_robot3r(datos,p)
% Nube de puntos muestreada, no frontera exacta ni volumen sin colisiones.
P=datos.P*1000; paso=max(1,ceil(size(P,2)/60000)); ind=1:paso:size(P,2);
figure('Name','Espacio geometrico 3R');
scatter3(P(1,ind),P(2,ind),P(3,ind),3,P(3,ind),'filled');
hold on; grid on; axis equal;
xl=[min(P(1,:)),max(P(1,:))]; yl=[min(P(2,:)),max(P(2,:))];
patch([xl(1) xl(2) xl(2) xl(1)],[yl(1) yl(1) yl(2) yl(2)], ...
      [0 0 0 0],[0.5 0.5 0.5],'FaceAlpha',0.10,'EdgeColor','none');
xlabel('x [mm]'); ylabel('y [mm]'); zlabel('z [mm]');
title(sprintf('Muestra geometrica: d=%+.0f mm; %d posturas',p.d*1000,datos.total));
cb=colorbar; ylabel(cb,'Altura terminal [mm]'); view(40,24);
% La zona z<0 se conserva para mostrar el alcance del modelo sin colisiones.
pl=datos.plano;
figure('Name','Plano de elevacion y singularidades');
subplot(1,2,1);
scatter(pl.rho(:)*1000,pl.zeta(:)*1000,5,pl.q3(:)*180/pi,'filled');
hold on; grid on; axis equal;
q2=linspace(p.qmin(2),p.qmax(2),400);
plot((p.a2+p.LT)*cos(q2)*1000,(p.a2+p.LT)*sin(q2)*1000,'r-','LineWidth',1.5);
for sg=[-1,1]
    beta=sg*acos(-p.a2*cos(q2)/p.LT);
    q3=beta-q2; dentro=(q3>=p.qmin(3)&q3<=p.qmax(3));
    zz=p.a2*sin(q2(dentro))+p.LT*sin(beta(dentro));
    plot(zeros(size(zz)),1000*zz,'m-','LineWidth',1.4);
end
xl=xlim; plot(xl,[-p.h -p.h]*1000,'k:','LineWidth',1.2);
xlabel('rho [mm]'); ylabel('z-h [mm]');
title('Muestra planar; rojo q3=0, magenta rho=0');
cb=colorbar; ylabel(cb,'q3 [grados]');
subplot(1,2,2);
imagesc(datos.v{3}*180/pi,datos.v{2}*180/pi,1000*pl.sigma_min);
set(gca,'YDir','normal'); hold on;
contour(pl.q3*180/pi,pl.q2*180/pi,pl.rho,[0 0],'m','LineWidth',1.5);
plot([0 0],[p.qmin(2),p.qmax(2)]*180/pi,'r-','LineWidth',1.3);
xlabel('q3 [grados]'); ylabel('q2 [grados]');
title('sigma minima [mm/rad]'); colorbar;
end
