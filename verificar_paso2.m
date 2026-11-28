% Ejecutar este archivo desde la carpeta matlab del proyecto.
% No requiere Robotics Toolbox ni Symbolic Math Toolbox.
clear; clc; close all;
rng(20261128,'twister');
signos=[1 1; 1 -1; -1 1; -1 -1];
qcasos=[0 0 0; 90 0 0; 0 30 0; 0 0 60; 20 30 -60]; % grados
maxProducto=0; maxRotacion=0; maxDeterminante=0;
fprintf('MODELO PROPUESTO: 180 mm interpretados como proyeccion.\n');
for k=1:size(signos,1)
    p=parametros_robot3r(signos(k,1),signos(k,2),false);
    fprintf('\nSignos [%+d %+d], d=%+.3f mm\n',signos(k,1),signos(k,2),p.d*1000);
    for j=1:size(qcasos,1)
        q=qcasos(j,:)'*pi/180;
        [T,info]=fk_robot3r(q,p);
        fprintf('q=[%6.1f %6.1f %6.1f] deg -> p=[%9.3f %9.3f %9.3f] mm\n', ...
           qcasos(j,1),qcasos(j,2),qcasos(j,3),1000*T(1,4),1000*T(2,4),1000*T(3,4));
        assert(info.error_producto<1e-12,'Fallo del producto DH.');
    end
    for j=1:250
        q=p.qmin+(p.qmax-p.qmin).*rand(3,1);
        [T,info]=fk_robot3r(q,p); R=T(1:3,1:3);
        maxProducto=max(maxProducto,info.error_producto);
        maxRotacion=max(maxRotacion,norm(R'*R-eye(3),'fro'));
        maxDeterminante=max(maxDeterminante,abs(det(R)-1));
        assert(norm(T(4,:)-[0 0 0 1])<1e-12,'Fila homogenea incorrecta.');
    end
    [T0,~]=fk_robot3r([0;0;0],p);
    assert(norm(T0(1:3,4)-[p.a2+p.LT;-p.d;p.h])<1e-12,'Postura cero incorrecta.');
    assert(norm(T0(1:3,1:3)-eye(3),'fro')<1e-12,'Orientacion cero incorrecta.');
end
assert(maxProducto<1e-12 && maxRotacion<1e-12 && maxDeterminante<1e-12);
fprintf('\n1000 configuraciones comprobadas.\n');
fprintf('Error max producto DH/formula: %.3e\n',maxProducto);
fprintf('Error max R''R-I: %.3e\n',maxRotacion);
fprintf('Error max det(R)-1: %.3e\n',maxDeterminante);
% Ejemplo de dibujo: estos signos son ILUSTRATIVOS, no confirmados.
p=parametros_robot3r(1,-1,false);
dibujar_robot3r([20;30;-60]*pi/180,p);
% Alternativa si 180 mm es una distancia tridimensional entre S y E:
p3d=parametros_robot3r(1,-1,true);
fprintf('\nSi |SE|=180 mm en 3D, la proyeccion a2 es %.6f mm.\n',p3d.a2*1000);
