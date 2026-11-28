function resumen=comparar_robot_s9(escenario)
% Ejecuta PID/LQR/LQG en el mismo SLX. Comparacion sin ruido por defecto.
if nargin<1,escenario='trayectoria';end
tipos={'PID','LQR','LQG'};salidas=cell(1,3);metricas=zeros(3,7);
for k=1:3
 [salidas{k},S9]=ejecutar_robot_s9(tipos{k},escenario,false,false);
 [t,e]=extraer_robot_s9(salidas{k},'error_q');[~,u]=extraer_robot_s9(salidas{k},'tau_cmd');
 metricas(k,1:3)=sqrt(mean(e.^2,1))*180/pi;
 metricas(k,4:6)=max(abs(u),[],1);
 metricas(k,7)=t(end);
 assert(abs(t(end)-S9.tFinal)<1e-8,'La simulacion no completo el horizonte.');
end
resumen=array2table(metricas,'RowNames',tipos,'VariableNames', ...
 {'RMSE_base_deg','RMSE_hombro_deg','RMSE_codo_deg','Pico_base_Nm','Pico_hombro_Nm','Pico_codo_Nm','Tiempo_s'});
disp(resumen);
figure('Name',['Simulink: ',char(escenario)]);
for j=1:3
 subplot(3,1,j);hold on;
 [t,qr]=extraer_robot_s9(salidas{1},'q_ref');plot(t,qr(:,j)*180/pi,'k--','DisplayName','Referencia');
 for k=1:3
  [t,q]=extraer_robot_s9(salidas{k},'q_real');plot(t,q(:,j)*180/pi,'DisplayName',tipos{k});
 end
 grid on;ylabel(sprintf('q%d [grados]',j));if j==1,legend('Location','best');end
end
xlabel('Tiempo [s]');
root=fileparts(mfilename('fullpath'));
writetable(resumen,fullfile(root,'resultados',['comparacion_',char(escenario),'.csv']),'WriteRowNames',true);
if strcmpi(escenario,'trayectoria')
 fprintf('Contraste con el paso 8 Python (tolerancia de posicion: 0.10 grados):\n');
 for k=1:3
  ref=readmatrix(fullfile(root,'referencias_python',['tray_',tipos{k},'.csv']));
  [t,q]=extraer_robot_s9(salidas{k},'q_real');qpy=interp1(ref(:,1),ref(:,2:4),t,'linear');
  delta=max(abs(q-qpy),[],'all')*180/pi;
  fprintf('%s: max |qSimulink-qPython| = %.6g grados.\n',tipos{k},delta);
  if delta>.10
   warning('RobotS9:Desacuerdo', ...
    '%s supera el umbral. Revisar muestreo/parametros/orden de actualizacion antes de presentar equivalencia.',tipos{k});
  end
 end
end
end
