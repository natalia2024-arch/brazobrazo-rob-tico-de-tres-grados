% Ejecutar desde la carpeta matlab. Unidades: m y rad en las funciones.
clear; clc; close all;
p=parametros_robot3r(1,-1,false); % Solo escenario ilustrativo: d=+6 mm.
qOriginal=[20;30;-60]*pi/180;
[Td,~]=fk_robot3r(qOriginal,p);
pos=Td(1:3,4); % Objetivo calculado, no medido en el prototipo.
op=struct('qref',[0;0;0],'aplicar_limites',false);
[Qgeo,infoGeo]=ik_robot3r(pos,p,op);
fprintf('Objetivo [mm]: %.6f %.6f %.6f\n',1000*pos);
fprintf('\nRamas geometricas (columnas, grados):\n'); disp(Qgeo*180/pi);
op.aplicar_limites=true;
[Q,info]=ik_robot3r(pos,p,op);
fprintf('Soluciones dentro de limites provisionales (grados):\n'); disp(Q*180/pi);
fprintf('Estado: %s; error maximo directo: %.3e m\n', ...
        info.estado,max(info.errores_pos));
if ~isempty(Q), dibujar_robot3r(Q(:,1),p); end
% Si ademas se exige la orientacion original, queda solo la rama compatible.
op.Rd=Td(1:3,1:3);
[Qpose,infoPose]=ik_robot3r(pos,p,op);
fprintf('\nSoluciones con orientacion compatible (grados):\n'); disp(Qpose*180/pi);
fprintf('Estado con orientacion: %s\n',infoPose.estado);
% Ejemplos de objetivos inalcanzables:
[~,fuera1]=ik_robot3r([0;0;p.h],p);
[~,fuera2]=ik_robot3r([0.5;0;p.h],p);
fprintf('\nObjetivo en eje de base: %s\n',fuera1.estado);
fprintf('Objetivo a 0.5 m: %s\n',fuera2.estado);
% Para otra posicion, sustituir pos por [x;y;z]/1000 con datos en mm.
% No se abre ningun puerto ni se generan ordenes STEP/DIR.
