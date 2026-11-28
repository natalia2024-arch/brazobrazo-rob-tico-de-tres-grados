% Abrir la carpeta matlab y ejecutar. El escenario d=6 mm es ilustrativo.
clear; clc; close all;
p=parametros_robot3r(1,-1,false);
datos=malla_espacio_robot3r(p);
graficar_espacio_robot3r(datos,p);
fprintf('Posturas en la malla: %d\n',datos.total);
fprintf('Extremos MUESTREADOS por coordenada, mm [min max]:\n');
disp(datos.extremos_malla*1000);
q=[20;30;-60]*pi/180;
[Jv,Jw,J,info]=jacobiano_robot3r(q,p);
fprintf('Jacobiano de posicion Jv [m/rad]:\n'); disp(Jv);
fprintf('Jacobiano angular Jw:\n'); disp(Jw);
fprintf('Rango de posicion: %d; rango completo 6x3: %d\n', ...
        info.rango_posicion,info.rango_completo);
fprintf('Valores singulares [m/rad]:\n'); disp(info.sigma);
fprintf('Condicion %.6f; manipulabilidad %.6e\n',info.condicion,info.manipulabilidad);
qd=[5;-3;4]*pi/180;
fprintf('Para qd=[5;-3;4] grados/s, v=[mm/s]:\n'); disp(1000*Jv*qd);
fprintf('omega [rad/s]:\n'); disp(Jw*qd);
% Barrido del codo manteniendo q1=20 y q2=30 grados.
q3rad=acos(-p.a2*cos(30*pi/180)/p.LT)-30*pi/180;
q3s=unique([linspace(-135,135,901)*pi/180,q3rad]);
sig=zeros(3,numel(q3s)); kap=zeros(size(q3s)); w=kap;
for k=1:numel(q3s)
    [~,~,~,m]=jacobiano_robot3r([20*pi/180;30*pi/180;q3s(k)],p);
    sig(:,k)=m.sigma;kap(k)=m.condicion;w(k)=m.manipulabilidad;
end
figure('Name','Valores singulares y condicionamiento');
subplot(3,1,1);plot(q3s*180/pi,sig'*1000);grid on;
ylabel('sigma [mm/rad]');legend('maxima','intermedia','minima');
subplot(3,1,2);semilogy(q3s*180/pi,kap);grid on;ylabel('Condicion');
subplot(3,1,3);plot(q3s*180/pi,w);grid on;
xlabel('q3 [grados]');ylabel('Manipulabilidad [m^3]');
% Comparacion ilustrativa de inversa diferencial normal y amortiguada.
qs=[20;30;0]*pi/180;[Js,~,~,~]=jacobiano_robot3r(qs,p);
[U,~,~]=svd(Js);vd=0.005*U(:,end); % Direccion perdida en qs.
fprintf('\nComparacion para una velocidad de 5 mm/s, lambda=0.01 m/rad:\n');
for codo=[-60,-1,0]
    qt=[20;30;codo]*pi/180;
    [~,a]=velocidad_inversa_robot3r(qt,vd,p,0);
    [~,b]=velocidad_inversa_robot3r(qt,vd,p,0.01);
    fprintf('q3=%6.1f: norma qd pinv=%.4f, DLS=%.4f rad/s; error DLS=%.4f mm/s\n', ...
             codo,a.norma_qd,b.norma_qd,1000*b.error_velocidad);
end
% No se abre comunicacion ni se escriben ordenes en el hardware.
