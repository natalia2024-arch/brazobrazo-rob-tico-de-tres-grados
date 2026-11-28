function graficar_paso8(casos,prefijo)
figure('Name',['Comparacion ',prefijo]);tipos={'PID','LQR','LQG'};
for i=1:3
 subplot(3,1,i);hold on;r=casos.([prefijo,'_LQG']).datos;
 plot(r(:,1),r(:,13+i)*180/pi,'k--','DisplayName','Referencia');
 for j=1:3
  r=casos.([prefijo,'_',tipos{j}]).datos;plot(r(:,1),r(:,i+1)*180/pi,'DisplayName',tipos{j});
 end
 grid on;ylabel(sprintf('q%d [grados]',i));if i==1,legend('Location','best');end
end
xlabel('Tiempo [s]');
end
