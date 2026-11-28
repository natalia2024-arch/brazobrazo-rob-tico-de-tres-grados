% Ejecutar este script desde la carpeta matlab/.
clear;clc;close all;
p=parametros_robot3r(1,-1,false); % Escenario d=+6 mm, no signo medido.
cfg=configurar_paso5(p);
tr=planificar_paso5(p,cfg);
graficar_paso5(tr,p);
carpeta=fullfile(fileparts(mfilename('fullpath')),'..','resultados_matlab');
exportar_paso5(tr,carpeta);
fprintf('PLAN ILUSTRATIVO, NO EJECUTADO EN HARDWARE\n');
fprintf('Duracion: %.2f s; muestras: %d; Ts: %.3f s\n',tr.t(end),numel(tr.t),cfg.Ts);
fprintf('Picos qd [grados/s]:\n');disp(tr.resumen.pico_vel_rad_s*180/pi);
fprintf('Picos qdd [grados/s^2]:\n');disp(tr.resumen.pico_acel_rad_s2*180/pi);
fprintf('Altura terminal minima: %.3f mm\n',1000*tr.resumen.altura_min_m);
fprintf('Sigma minima: %.3f mm/rad; condicion maxima: %.4f\n', ...
        1000*tr.resumen.sigma_min_m_rad,tr.resumen.condicion_max);
fprintf('CSV exportados a: %s\n',carpeta);
fprintf('No se ha comprobado captura del frasco ni colisiones.\n');
