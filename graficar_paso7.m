function graficar_paso7(casos)
nombres={'PI + G','PID sin G','PID + G'};
figure('Name','Seguimiento PI/PID');
for i=1:3
 subplot(3,1,i);hold on;
 z=casos{3}.datos;plot(z(:,1),z(:,7+i)*180/pi,'k--','DisplayName','Referencia');
 for j=1:3,z=casos{j}.datos;plot(z(:,1),z(:,1+i)*180/pi,'DisplayName',nombres{j});end
 ylabel(sprintf('q%d [grados]',i));grid on;
 if i==1,legend('Location','best');end
end
xlabel('Tiempo [s]');
figure('Name','Error y torque');
for i=1:3
 subplot(3,2,2*i-1);hold on;
 for j=2:3,z=casos{j}.datos;plot(z(:,1),z(:,10+i)*180/pi,'DisplayName',nombres{j});end
 ylabel(sprintf('e%d [grados]',i));grid on;
 subplot(3,2,2*i);hold on;
 for j=2:3,z=casos{j}.datos;plot(z(:,1),z(:,13+i),'DisplayName',nombres{j});end
 ylabel(sprintf('tau%d [N*m]',i));grid on;
end
legend('Location','best');xlabel('Tiempo [s]');
end
