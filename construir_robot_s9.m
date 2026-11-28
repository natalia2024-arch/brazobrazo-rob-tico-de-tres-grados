function modelo=construir_robot_s9(S9)
% Construccion programatica para R2026b. No finge disponer de un SLX probado.
% Los MATLAB Function se incrustan en el SLX; estados en bloques nativos.
if nargin<1,S9=configurar_robot_s9();end
root=fileparts(mfilename('fullpath'));modelo='robot3r_controles_s9';
archivo=fullfile(root,[modelo,'.slx']);
assert(license('test','Simulink'),'Se necesita licencia de Simulink.');
if bdIsLoaded(modelo)
 assert(strcmp(get_param(modelo,'Dirty'),'off'), ...
  'Guarde o cierre los cambios pendientes del modelo antes de reconstruirlo.');
 close_system(modelo,0);
end
if isfile(archivo)
 stamp=char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
 copyfile(archivo,fullfile(root,[modelo,'_respaldo_',stamp,'.slx']));
end
load_system('simulink');new_system(modelo);
ws=get_param(modelo,'ModelWorkspace');assignin(ws,'S9',S9);
set_param(modelo,'SolverType','Fixed-step','Solver','ode4', ...
 'FixedStep',num2str(S9.pasoSolver,17),'StartTime','0', ...
 'StopTime',num2str(S9.tFinal,17),'ReturnWorkspaceOutputs','on', ...
 'AlgebraicLoopMsg','error');

% Referencias y perturbaciones repetibles, todas discretas a Ts.
fuente(modelo,'Referencia_q','S9.refQ',[25 70 175 105]);
fuente(modelo,'Referencia_vel','S9.refV',[25 145 175 180]);
fuente(modelo,'Ruido_encoder','S9.ruidoY',[1150 150 1295 185]);
fuente(modelo,'Perturbacion_torque','S9.ruidoTau',[765 420 905 455]);

crearPID([modelo,'/PID_gravedad'],root,[380 55 545 175]);
crearLQR([modelo,'/LQR_estado_ideal'],[380 245 545 345]);
crearLQG([modelo,'/LQG_Kalman'],[380 435 545 565]);
agregar(modelo,'simulink/Sources/Constant','Elegir_control', ...
 [610 50 790 85],'Value','S9.modo');
agregar(modelo,'simulink/Signal Routing/Multiport Switch','Selector_control', ...
 [665 240 710 380],'Inputs','3','DataPortOrder','One-based contiguous');
agregar(modelo,'simulink/Discrete/Zero-Order Hold','Retencion_torque_10ms', ...
 [765 280 905 315],'SampleTime','S9.Ts');
agregar(modelo,'simulink/Math Operations/Sum','Torque_total', ...
 [935 335 960 380],'Inputs','++');
crearPlanta([modelo,'/Planta_no_lineal_3R'],root,[1015 325 1180 405]);
agregar(modelo,'simulink/Discrete/Zero-Order Hold','Muestreo_estado_10ms', ...
 [1230 335 1365 370],'SampleTime','S9.Ts');
agregar(modelo,'simulink/Signal Routing/Demux','Posicion_velocidad', ...
 [1410 325 1420 410],'Outputs','[3 3]');
agregar(modelo,'simulink/Math Operations/Sum','Medicion_encoder', ...
 [1340 160 1370 195],'Inputs','++');
agregar(modelo,'simulink/Math Operations/Sum','Error_posicion', ...
 [1480 70 1510 110],'Inputs','+-');

con(modelo,'Referencia_q/1','PID_gravedad/1');
con(modelo,'Referencia_vel/1','PID_gravedad/2');
con(modelo,'Medicion_encoder/1','PID_gravedad/3');
con(modelo,'Referencia_q/1','LQR_estado_ideal/1');
con(modelo,'Muestreo_estado_10ms/1','LQR_estado_ideal/2');
con(modelo,'Referencia_q/1','LQG_Kalman/1');
con(modelo,'Medicion_encoder/1','LQG_Kalman/2');
con(modelo,'Retencion_torque_10ms/1','LQG_Kalman/3');
con(modelo,'Elegir_control/1','Selector_control/1');
con(modelo,'PID_gravedad/1','Selector_control/2');
con(modelo,'LQR_estado_ideal/1','Selector_control/3');
con(modelo,'LQG_Kalman/1','Selector_control/4');
con(modelo,'Selector_control/1','Retencion_torque_10ms/1');
con(modelo,'Retencion_torque_10ms/1','Torque_total/1');
con(modelo,'Perturbacion_torque/1','Torque_total/2');
con(modelo,'Torque_total/1','Planta_no_lineal_3R/1');
con(modelo,'Planta_no_lineal_3R/1','Muestreo_estado_10ms/1');
con(modelo,'Muestreo_estado_10ms/1','Posicion_velocidad/1');
con(modelo,'Posicion_velocidad/1','Medicion_encoder/1');
con(modelo,'Ruido_encoder/1','Medicion_encoder/2');
con(modelo,'Referencia_q/1','Error_posicion/1');
con(modelo,'Posicion_velocidad/1','Error_posicion/2');

% Scopes y conversion SOLO visual. El lazo trabaja en radianes y N*m.
ganancia(modelo,'Referencia_grados','180/pi',[1480 480 1555 510],false);
ganancia(modelo,'Posicion_grados','180/pi',[1480 540 1555 570],false);
agregar(modelo,'simulink/Signal Routing/Mux','Unir_angulos', ...
 [1600 485 1610 575],'Inputs','2');
agregar(modelo,'simulink/Sinks/Scope','Angulos_en_grados',[1660 510 1720 555]);
con(modelo,'Referencia_q/1','Referencia_grados/1');
con(modelo,'Posicion_velocidad/1','Posicion_grados/1');
con(modelo,'Referencia_grados/1','Unir_angulos/1');
con(modelo,'Posicion_grados/1','Unir_angulos/2');
con(modelo,'Unir_angulos/1','Angulos_en_grados/1');
ganancia(modelo,'Error_grados','180/pi',[1550 75 1625 105],false);
agregar(modelo,'simulink/Sinks/Scope','Error_en_grados',[1660 65 1720 110]);
con(modelo,'Error_posicion/1','Error_grados/1');con(modelo,'Error_grados/1','Error_en_grados/1');
agregar(modelo,'simulink/Sinks/Scope','Torques_Nm',[1660 175 1720 220]);
con(modelo,'Retencion_torque_10ms/1','Torques_Nm/1');
agregar(modelo,'simulink/Signal Routing/Demux','Separar_estimacion', ...
 [1430 670 1440 745],'Outputs','[3 3]');
ganancia(modelo,'Velocidad_real_grados','180/pi',[1480 640 1555 670],false);
ganancia(modelo,'Velocidad_Kalman_grados','180/pi',[1480 710 1555 740],false);
agregar(modelo,'simulink/Signal Routing/Mux','Unir_velocidades', ...
 [1600 650 1610 740],'Inputs','2');
agregar(modelo,'simulink/Sinks/Scope','Velocidades_Kalman',[1660 675 1720 720]);
con(modelo,'LQG_Kalman/2','Separar_estimacion/1');
con(modelo,'Posicion_velocidad/2','Velocidad_real_grados/1');
con(modelo,'Separar_estimacion/2','Velocidad_Kalman_grados/1');
con(modelo,'Velocidad_real_grados/1','Unir_velocidades/1');
con(modelo,'Velocidad_Kalman_grados/1','Unir_velocidades/2');
con(modelo,'Unir_velocidades/1','Velocidades_Kalman/1');
agregar(modelo,'simulink/Sinks/Terminator','Posicion_estimada_no_graficada', ...
 [1490 785 1510 805]);con(modelo,'Separar_estimacion/1','Posicion_estimada_no_graficada/1');

% Comprobacion de limites provisionales; se detiene en lugar de recortar q.
funcion(modelo,'Comprobar_limites',fullfile(root,'bloques','limites_s9.m'), ...
 [1015 650 1175 710]);
agregar(modelo,'simulink/Sources/Constant','Limites_provisionales', ...
 [785 720 945 750],'Value','S9.limites');
agregar(modelo,'simulink/Model Verification/Assertion','Detener_fuera_de_limites', ...
 [1230 655 1370 705]);
con(modelo,'Planta_no_lineal_3R/1','Comprobar_limites/1');
con(modelo,'Limites_provisionales/1','Comprobar_limites/2');
con(modelo,'Comprobar_limites/1','Detener_fuera_de_limites/1');

% Logs muestreados; no limitados a las ultimas 1000 muestras.
logs={ 'q_ref','Referencia_q/1'; 'q_real','Posicion_velocidad/1'; ...
 'v_real','Posicion_velocidad/2'; 'tau_cmd','Retencion_torque_10ms/1'; ...
 'error_q','Error_posicion/1'; 'xhat_lqg','LQG_Kalman/2'; ...
 'y_medida','Medicion_encoder/1'; 'tau_dist','Perturbacion_torque/1'};
for k=1:size(logs,1)
 nombre=['Guardar_',logs{k,1}];
 agregar(modelo,'simulink/Sinks/To Workspace',nombre,[1790 60+70*k 1930 90+70*k], ...
  'VariableName',logs{k,1},'SaveFormat','Timeseries','MaxDataPoints','inf','SampleTime','S9.Ts');
 con(modelo,logs{k,2},[nombre,'/1']);
end
anotar(modelo,'CONTROL: S9.modo = 1 PID+G | 2 LQR | 3 LQG. Elegir ANTES de Run.',[340 15]);
anotar(modelo,'Modelo de barras ilustrativo. Torques articulares ideales: no STEP/DIR.',[990 275]);
anotar(modelo,'Angulos: referencias 1-3 y posiciones reales 4-6. Todos en grados.',[1440 450]);
anotar(modelo,'Kalman muestra velocidades reales 1-3 y estimadas 4-6, aun si no esta seleccionado.',[1360 610]);
anotar(modelo,'VERDE: control | AZUL: planta | NARANJA: observador | Ts = 0.01 s',[25 645]);
set_param([modelo,'/PID_gravedad'],'BackgroundColor','green');
set_param([modelo,'/LQR_estado_ideal'],'BackgroundColor','green');
set_param([modelo,'/LQG_Kalman'],'BackgroundColor','orange');
set_param([modelo,'/Planta_no_lineal_3R'],'BackgroundColor','lightBlue');

% Guardar ANTES de compilar: si aparece un error, el diagrama queda revisable.
save_system(modelo,archivo);
try
 set_param(modelo,'SimulationCommand','update');
 save_system(modelo,archivo);
catch ME
 open_system(modelo);
 fprintf(2,'El diagrama quedo guardado; revise Diagnostic Viewer: %s\n',ME.message);
 rethrow(ME);
end
open_system(modelo);set_param(modelo,'ZoomFactor','FitSystem');
fprintf('SLX construido y actualizado en MATLAB: %s\n',archivo);
end

function crearPlanta(path,root,pos)
subsystem(path,pos);
puerto(path,'Torque',1,[25 155 55 175],false);
agregar(path,'simulink/Continuous/Integrator','Estado_continuo', ...
 [150 55 200 95],'InitialCondition','S9.xInit');
funcion(path,'Lagrange',fullfile(root,'bloques','derivada_planta_s9.m'),[315 145 475 235]);
agregar(path,'simulink/Sources/Constant','Parametros_fisicos', ...
 [125 260 275 290],'Value','S9.planta');
puerto(path,'Estado_q_y_velocidad',1,[530 60 560 80],true);
con(path,'Estado_continuo/1','Lagrange/1');con(path,'Torque/1','Lagrange/2');
con(path,'Parametros_fisicos/1','Lagrange/3');con(path,'Lagrange/1','Estado_continuo/1');
con(path,'Estado_continuo/1','Estado_q_y_velocidad/1');
end

function crearPID(path,root,pos)
subsystem(path,pos);puerto(path,'Referencia_q',1,[25 50 55 70],false);
puerto(path,'Referencia_vel',2,[25 110 55 130],false);
puerto(path,'Posicion_medida',3,[25 170 55 190],false);
agregar(path,'simulink/Discrete/Unit Delay','Estado_PID', ...
 [150 265 245 310],'SampleTime','S9.Ts','InitialCondition','S9.pidInit');
agregar(path,'simulink/Sources/Constant','Ganancias_y_gravedad', ...
 [120 370 285 400],'Value','S9.pid');
funcion(path,'PID_filtro_antiwindup',fullfile(root,'bloques','pid_discreto_s9.m'),[375 90 570 265]);
puerto(path,'Torque_limitado',1,[665 115 695 135],true);
con(path,'Referencia_q/1','PID_filtro_antiwindup/1');con(path,'Referencia_vel/1','PID_filtro_antiwindup/2');
con(path,'Posicion_medida/1','PID_filtro_antiwindup/3');con(path,'Estado_PID/1','PID_filtro_antiwindup/4');
con(path,'Ganancias_y_gravedad/1','PID_filtro_antiwindup/5');
con(path,'PID_filtro_antiwindup/1','Torque_limitado/1');con(path,'PID_filtro_antiwindup/2','Estado_PID/1');
end

function crearLQR(path,pos)
subsystem(path,pos);puerto(path,'Referencia_q',1,[25 40 55 60],false);
puerto(path,'Estado_ideal',2,[25 200 55 220],false);
agregar(path,'simulink/Sources/Constant','q0',[110 100 175 130],'Value','S9.q0');
agregar(path,'simulink/Sources/Constant','x0',[110 265 175 295],'Value','S9.x0');
agregar(path,'simulink/Sources/Constant','tau0',[380 280 450 310],'Value','S9.tau0');
agregar(path,'simulink/Math Operations/Sum','Desvio_ref',[225 40 250 70],'Inputs','+-');
agregar(path,'simulink/Math Operations/Sum','Desvio_estado',[225 190 250 220],'Inputs','+-');
ganancia(path,'Precompensador_Nd','S9.Nd',[310 40 440 80],true);
ganancia(path,'Realimentacion_Fd','-S9.Fd',[310 190 440 230],true);
agregar(path,'simulink/Math Operations/Sum','Torque_bruto',[500 120 525 180],'Inputs','+++');
saturacion(path,'Saturacion',[585 130 695 170]);puerto(path,'Torque_limitado',1,[745 140 775 160],true);
con(path,'Referencia_q/1','Desvio_ref/1');con(path,'q0/1','Desvio_ref/2');
con(path,'Estado_ideal/1','Desvio_estado/1');con(path,'x0/1','Desvio_estado/2');
con(path,'Desvio_ref/1','Precompensador_Nd/1');con(path,'Desvio_estado/1','Realimentacion_Fd/1');
con(path,'Precompensador_Nd/1','Torque_bruto/1');con(path,'Realimentacion_Fd/1','Torque_bruto/2');
con(path,'tau0/1','Torque_bruto/3');con(path,'Torque_bruto/1','Saturacion/1');
con(path,'Saturacion/1','Torque_limitado/1');
end

function crearLQG(path,pos)
subsystem(path,pos);puerto(path,'Referencia_q',1,[25 40 55 60],false);
puerto(path,'Posicion_medida',2,[25 215 55 235],false);
puerto(path,'Torque_aplicado',3,[25 365 55 385],false);
agregar(path,'simulink/Sources/Constant','q0',[100 135 165 165],'Value','S9.q0');
agregar(path,'simulink/Sources/Constant','tau0',[100 440 165 470],'Value','S9.tau0');
agregar(path,'simulink/Math Operations/Sum','Desvio_ref',[225 40 250 70],'Inputs','+-');
agregar(path,'simulink/Math Operations/Sum','Innovacion_entrada',[225 205 250 235],'Inputs','+-');
agregar(path,'simulink/Math Operations/Sum','Desvio_torque',[225 355 250 385],'Inputs','+-');
agregar(path,'simulink/Signal Routing/Mux','Entrada_observador',[310 235 320 365],'Inputs','2');
% Unit Delay explicito: salida = estimacion A PRIORI. Rompe el lazo
% de forma estructural; no hay termino de paso directo desde u o y.
agregar(path,'simulink/Discrete/Unit Delay','Predictor_Kalman', ...
 [385 250 565 300],'InitialCondition','zeros(6,1)','SampleTime','S9.Ts');
ganancia(path,'A_observador','S9.Aobs',[385 515 540 555],true);
ganancia(path,'B_observador','S9.Bobs',[385 590 540 630],true);
agregar(path,'simulink/Math Operations/Sum','Actualizar_estimacion', ...
 [615 540 640 585],'Inputs','++');
ganancia(path,'Precompensador_Nd','S9.Nd',[400 40 550 80],true);
ganancia(path,'Realimentacion_Fd','-S9.Fd',[615 195 745 235],true);
agregar(path,'simulink/Math Operations/Sum','Torque_bruto',[805 110 830 180],'Inputs','+++');
saturacion(path,'Saturacion',[885 125 995 170]);puerto(path,'Torque_limitado',1,[1050 140 1080 160],true);
agregar(path,'simulink/Sources/Constant','x0',[610 430 675 460],'Value','S9.x0');
agregar(path,'simulink/Math Operations/Sum','Estado_estimado_absoluto',[805 310 830 355],'Inputs','++');
puerto(path,'Estado_estimado',2,[1050 325 1080 345],true);
con(path,'Referencia_q/1','Desvio_ref/1');con(path,'q0/1','Desvio_ref/2');
con(path,'Posicion_medida/1','Innovacion_entrada/1');con(path,'q0/1','Innovacion_entrada/2');
con(path,'Torque_aplicado/1','Desvio_torque/1');con(path,'tau0/1','Desvio_torque/2');
con(path,'Desvio_torque/1','Entrada_observador/1');con(path,'Innovacion_entrada/1','Entrada_observador/2');
con(path,'Entrada_observador/1','B_observador/1');
con(path,'Predictor_Kalman/1','A_observador/1');
con(path,'A_observador/1','Actualizar_estimacion/1');
con(path,'B_observador/1','Actualizar_estimacion/2');
con(path,'Actualizar_estimacion/1','Predictor_Kalman/1');
con(path,'Desvio_ref/1','Precompensador_Nd/1');
con(path,'Predictor_Kalman/1','Realimentacion_Fd/1');
con(path,'Precompensador_Nd/1','Torque_bruto/1');con(path,'Realimentacion_Fd/1','Torque_bruto/2');
con(path,'tau0/1','Torque_bruto/3');con(path,'Torque_bruto/1','Saturacion/1');con(path,'Saturacion/1','Torque_limitado/1');
con(path,'Predictor_Kalman/1','Estado_estimado_absoluto/1');con(path,'x0/1','Estado_estimado_absoluto/2');
con(path,'Estado_estimado_absoluto/1','Estado_estimado/1');
end

function subsystem(path,pos)
add_block('simulink/Ports & Subsystems/Subsystem',path,'Position',pos);
b=find_system(path,'SearchDepth',1,'Type','Block');
for k=1:numel(b),if ~strcmp(b{k},path),delete_block(b{k});end,end
end
function puerto(sys,name,n,pos,salida)
if salida,lib='simulink/Ports & Subsystems/Out1';else,lib='simulink/Ports & Subsystems/In1';end
agregar(sys,lib,name,pos,'Port',num2str(n));
end
function fuente(sys,name,var,pos)
agregar(sys,'simulink/Sources/From Workspace',name,pos,'VariableName',var, ...
 'SampleTime','S9.Ts','Interpolate','off','OutputAfterFinalValue','Holding final value');
end
function saturacion(sys,name,pos)
agregar(sys,'simulink/Discontinuities/Saturation',name,pos, ...
 'UpperLimit','S9.tauMax','LowerLimit','-S9.tauMax');
end
function ganancia(sys,name,k,pos,matricial)
if matricial,tipo='Matrix(K*u)';else,tipo='Element-wise(K.*u)';end
agregar(sys,'simulink/Math Operations/Gain',name,pos,'Gain',k,'Multiplication',tipo);
end
function funcion(sys,name,archivo,pos)
path=[sys,'/',name];add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',pos);
ch=find(sfroot,'-isa','Stateflow.EMChart','Path',path);
assert(numel(ch)==1,'No se pudo encontrar MATLAB Function: %s',path);
ch.Script=fileread(archivo);
% Desde R2021b un vector columna puede salir como matriz 2-D. Forzar
% vectores 1-D mantiene compatibles Demux, Mux, Integrator y Unit Delay.
ch.VectorOutputs1D=true;ch.SupportVariableSizing=false;
end
function agregar(sys,lib,name,pos,varargin)
add_block(lib,[sys,'/',name],'Position',pos,varargin{:});
end
function con(sys,a,b)
add_line(sys,a,b,'autorouting','on');
end
function anotar(sys,txt,pos)
a=Simulink.Annotation(sys,txt);a.Position=pos;
end
