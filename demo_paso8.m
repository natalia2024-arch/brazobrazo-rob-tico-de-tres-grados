% Inicio. Requiere Control System Toolbox; no comunica con hardware.
clear;clc;close all;m=disenar_paso8(linealizar_paso8());
for nombre={'A','B','C','D','G','F','L','Fd','Ld'}
 fprintf('%s\n',nombre{1});disp(m.(nombre{1}));
end
fprintf('Rangos controlable/observable %d / %d\n',rank(ctrb(m.A,m.B)),rank(obsv(m.A,m.C)));
folder=fullfile(fileparts(mfilename('fullpath')),'..','resultados_matlab');
if ~exist(folder,'dir'),mkdir(folder);end
tipos={'PID','LQR','LQG'};casos=struct;
for j=1:3
 tipo=tipos{j};
 casos.(['reg_',tipo])=simular_paso8(m,tipo,'reg',false,false,.06);
 casos.(['ruido_',tipo])=simular_paso8(m,tipo,'reg',false,true,.06);
 casos.(['tray_',tipo])=simular_paso8(m,tipo,'tray',false,false,.06);
end
for j=2:3,casos.(['lineal_',tipos{j}])=simular_paso8(m,tipos{j},'reg',true,false,.06);end
casos.tray_LQG_80g=simular_paso8(m,'LQG','tray',false,false,.08);
nombres=fieldnames(casos);
for j=1:numel(nombres)
 r=casos.(nombres{j});fprintf('%s: %s, RMSE [deg] ',nombres{j},r.estado);disp(r.rmse_deg);
 writematrix(r.datos,fullfile(folder,[nombres{j},'.csv']));
end
graficar_paso8(casos,'reg');graficar_paso8(casos,'tray');
fc=frecuencia_paso8(m,false);fd=frecuencia_paso8(m,true);
fprintf('Continuo: Ms %.4f Mt %.4f; discreto: Ms %.4f Mt %.4f\n',fc.Ms,fc.Mt,fd.Ms,fd.Mt);
m2=disenar_paso8(linealizar_paso8([1 2]));save(fullfile(folder,'diseno.mat'),'m','m2');
disp('Se guardaron tambien las matrices y ganancias del caso 2 GDL con codo fijo.');
