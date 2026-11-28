% Inicio: abrir esta carpeta matlab/ y ejecutar demo_paso7.
clear;clc;close all;
[p,d,c]=configurar_paso7();
fprintf('Ganancias por articulacion: Kp, Ki, Kd (torque en N*m):\n');
disp([c.Kp,c.Ki,c.Kd]);
modos={'PI_G','PID','PID_G','PID_G'};masas=[.06,.06,.06,.08];
nombres={'PI_G','PID','PID_G','PID_G_80g'};casos=cell(1,4);
folder=fullfile(fileparts(mfilename('fullpath')),'..','resultados_matlab');
if ~exist(folder,'dir'),mkdir(folder);end
for j=1:4
 casos{j}=simular_paso7(p,d,c,modos{j},masas(j));r=casos{j};
 fprintf('%s: %s, t=%.2f s, RMSE [deg] ',nombres{j},r.estado,r.datos(end,1));disp(r.rmse_deg);
 writematrix(r.datos,fullfile(folder,[nombres{j},'.csv']));
end
graficar_paso7(casos);
fprintf('Los CSV MATLAB tienen las mismas 28 columnas del README, sin cabecera.\n');
fprintf('Modelo ilustrativo; no enviar estos torques directamente a STEP/DIR.\n');
