function graficar_paso5(tr,p)
% Graficas de REFERENCIAS, no resultados experimentales de seguimiento.
t=tr.t;deg=180/pi;nom={'Base','Hombro','Codo'};
figure('Name','Recorrido terminal propuesto');
plot3(1000*tr.pos(1,:),1000*tr.pos(2,:),1000*tr.pos(3,:),'LineWidth',1.5);
hold on;grid on;axis equal;
ids=[1 2 3 5 6];et={'P0/P7','P1/P3','P2','P4/P6','P5'};
scatter3(1000*tr.Ppuntos(1,ids),1000*tr.Ppuntos(2,ids),1000*tr.Ppuntos(3,ids),40,'filled');
for k=1:numel(ids)
    j=ids(k);text(1000*tr.Ppuntos(1,j)+3,1000*tr.Ppuntos(2,j)+3, ...
                 1000*tr.Ppuntos(3,j)+3,et{k});
end
xlabel('x [mm]');ylabel('y [mm]');zlabel('z [mm]');
title('Trayectoria terminal ilustrativa; colisiones no evaluadas');view(40,25);
figure('Name','Referencias articulares');
vals={tr.q*deg,tr.qd*deg,tr.qdd*deg};yl={'q [grados]','qd [grados/s]','qdd [grados/s^2]'};
for j=1:3
    subplot(3,1,j);plot(t,vals{j}');grid on;ylabel(yl{j});
    if j==1,legend(nom);end
end
xlabel('Tiempo [s]');
figure('Name','Referencias cartesianas');
vals={tr.pos*1000,tr.vel*1000,tr.acel*1000};yl={'Posicion [mm]','Velocidad [mm/s]','Aceleracion [mm/s^2]'};
for j=1:3
    subplot(3,1,j);plot(t,vals{j}');grid on;ylabel(yl{j});
    if j==1,legend('x','y','z');end
end
xlabel('Tiempo [s]');
figure('Name','Secuencia y regularidad');
subplot(3,1,1);stairs(t,tr.garra,'LineWidth',1.5);ylim([-0.1 1.1]);grid on;
ylabel('Garra ref.');title('0: solicitar apertura; 1: solicitar cierre');
subplot(3,1,2);plot(t,tr.beta*deg);ylim([-46 -44]);grid on;ylabel('q2+q3 [grados]');
subplot(3,1,3);yyaxis left;plot(t,1000*tr.sigma_min);ylabel('sigma min [mm/rad]');
yyaxis right;plot(t,tr.condicion);ylabel('Condicion');grid on;xlabel('Tiempo [s]');
% p se mantiene en la interfaz para facilitar la integracion con el modelo.
assert(p.a2>0);
end
