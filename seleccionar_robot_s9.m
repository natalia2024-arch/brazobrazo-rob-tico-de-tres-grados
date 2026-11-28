function S9=seleccionar_robot_s9(controlador,escenario,ruidoMedicion,ruidoProceso)
% Cambia la configuracion visible del SLX antes de pulsar Run.
if nargin<1,controlador='PID';end
if nargin<2,escenario='trayectoria';end
if nargin<3,ruidoMedicion=false;end
if nargin<4,ruidoProceso=false;end
modelo='robot3r_controles_s9';root=fileparts(mfilename('fullpath'));
S9=configurar_robot_s9(controlador,escenario,ruidoMedicion,ruidoProceso);
if ~bdIsLoaded(modelo)
 archivo=fullfile(root,[modelo,'.slx']);
 if isfile(archivo),load_system(archivo);else,construir_robot_s9(S9);end
end
ws=get_param(modelo,'ModelWorkspace');assignin(ws,'S9',S9);
set_param([modelo,'/Elegir_control'],'Value','S9.modo');
set_param(modelo,'StopTime',num2str(S9.tFinal,17),'FixedStep',num2str(S9.pasoSolver,17));
set_param(modelo,'SimulationCommand','update');open_system(modelo);
fprintf('Configuracion visible: %s | %s | ruido encoder=%d | ruido torque=%d. Pulse Run.\n', ...
 S9.controlador,S9.escenario,S9.ruidoMedicion,S9.ruidoProceso);
end
