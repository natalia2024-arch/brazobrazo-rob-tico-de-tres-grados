function modelo=iniciar_robot()
% UNICO COMANDO DE INICIO. Construye el .slx la primera vez y lo abre.
root=fileparts(mfilename('fullpath'));addpath(root);
modelo='robot3r_controles_s9';archivo=fullfile(root,[modelo,'.slx']);
if ~isfile(archivo)
 construir_robot_s9(configurar_robot_s9('PID','trayectoria',false,false));
else
 load_system(archivo);
end
open_system(modelo);
fprintf('\nModelo abierto: %s\n',archivo);
fprintf('Pulse Run. Por defecto: PID + gravedad, trayectoria, sin ruido.\n');
fprintf('Para cambiar y simular: salida=ejecutar_robot_s9(''LQG'',''trayectoria'');\n');
fprintf('Comparacion completa: comparar_robot_s9(''trayectoria'');\n');
fprintf('Prueba de compilacion y 3 simulaciones breves: validar_robot_s9;\n');
fprintf('La generacion/compilacion se realiza en SU MATLAB. No se ha ejecutado aqui.\n');
end
