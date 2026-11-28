function graficar_paso6(r)
% Curvas del EJEMPLO de barras, no identificacion ni prueba fisica.
nom={'Base','Hombro','Codo'};ley={'0 g','60 g supuestos','80 g supuestos'};
figure('Name','Torques articulares ideales por caso de carga');
for i=1:3
 subplot(3,1,i);plot(r.t,squeeze(r.tau(i,:,:)));grid on;
 ylabel([nom{i},' [N*m]']);if i==1,title('Barras equivalentes; J0 supuesto');legend(ley);end
end
xlabel('Tiempo [s]');
figure('Name','Descomposicion del torque, carga supuesta de 60 g');
for i=1:3
 subplot(3,1,i);plot(r.t,[r.tauM(i,:,2);r.tauC(i,:,2);r.tauG(i,:,2)]');grid on;
 ylabel([nom{i},' [N*m]']);if i==1,legend('M*qdd','C*qd','G');end
end
xlabel('Tiempo [s]');
figure('Name','Energia y potencia mecanica ideales');
subplot(3,1,1);plot(r.t,r.K');grid on;ylabel('K [J]');legend(ley);
subplot(3,1,2);plot(r.t,(r.U-r.U(:,1))');grid on;ylabel('U-U(0) [J]');
subplot(3,1,3);plot(r.t,r.potencia');grid on;ylabel('Potencia [W]');xlabel('Tiempo [s]');
end
