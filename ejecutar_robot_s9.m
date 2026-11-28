function [salida,S9]=ejecutar_robot_s9(controlador,escenario,ruidoMedicion,ruidoProceso)
% Configura, simula y guarda resultados. No reconstruye un SLX existente.
if nargin<1,controlador='PID';end
if nargin<2,escenario='trayectoria';end
if nargin<3,ruidoMedicion=false;end
if nargin<4,ruidoProceso=false;end
S9=seleccionar_robot_s9(controlador,escenario,ruidoMedicion,ruidoProceso);
modelo='robot3r_controles_s9';
entrada=Simulink.SimulationInput(modelo);
entrada=entrada.setVariable('S9',S9,'Workspace',modelo);
entrada=entrada.setModelParameter('StopTime',num2str(S9.tFinal,17), ...
 'ReturnWorkspaceOutputs','on');
salida=sim(entrada);
root=fileparts(mfilename('fullpath'));folder=fullfile(root,'resultados');
if ~exist(folder,'dir'),mkdir(folder);end
name=sprintf('%s_%s_ruido%d%d',S9.controlador,S9.escenario,S9.ruidoMedicion,S9.ruidoProceso);
save(fullfile(folder,[name,'.mat']),'salida','S9');
[t,q]=extraer_robot_s9(salida,'q_real');[~,e]=extraer_robot_s9(salida,'error_q');
[~,u]=extraer_robot_s9(salida,'tau_cmd');[~,qr]=extraer_robot_s9(salida,'q_ref');
cab={'t_s','q1_rad','q2_rad','q3_rad','qr1_rad','qr2_rad','qr3_rad', ...
 'e1_rad','e2_rad','e3_rad','tau1_Nm','tau2_Nm','tau3_Nm'};
writetable(array2table([t,q,qr,e,u],'VariableNames',cab),fullfile(folder,[name,'.csv']));
fprintf('Simulacion terminada en SU MATLAB: %s, t=%.3f s, %d muestras.\n',name,t(end),numel(t));
fprintf('RMSE [grados]: ');disp(sqrt(mean(e.^2,1))*180/pi);
fprintf('Resultados guardados en %s\n',folder);
end
