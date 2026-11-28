%% LQG continuo para el PUMA de 2 GDL
% Guardar junto a puma2dof.m. Ejecutar desde MATLAB.
% Requiere Control System Toolbox. El script usa torques articulares.
clear; clc; close all;
rad = pi/180;
assert(exist('puma2dof','file')==2,'Guarda puma2dof.m en la carpeta actual.');
assert(exist('lqr','file')~=0,'Se requiere Control System Toolbox.');

%% 1. Equilibrio y modelo lineal en coordenadas incrementales
qe = [30; 20]*rad;
xe = [qe; 0; 0];
[~,Me,~,tau_e,Jge] = puma2dof(qe(1),qe(2),0,0,0,0);
residuo_eq = dinamica(xe,tau_e);
assert(norm(residuo_eq,inf)<1e-10,'El punto nominal no es un equilibrio.');
A = [zeros(2), eye(2); -(Me\Jge), zeros(2)];
B = [zeros(2); Me\eye(2)];
C = [eye(2), zeros(2)];
D = zeros(2);
Gn = ss(A,B,C,D);

% Contraste por diferencias centrales de la dinamica no lineal.
h = 1e-5;
A_num = zeros(4);
B_num = zeros(4,2);
for k = 1:4
    dx = zeros(4,1);
    dx(k) = h;
    A_num(:,k) = (dinamica(xe+dx,tau_e)-dinamica(xe-dx,tau_e))/(2*h);
end
for k = 1:2
    du = zeros(2,1);
    du(k) = h;
    B_num(:,k) = (dinamica(xe,tau_e+du)-dinamica(xe,tau_e-du))/(2*h);
end
fprintf('1. MODELO LINEAL EN REPOSO\n');
disp('Torque de equilibrio [N*m]'); disp(tau_e);
disp('A'); disp(A); disp('B'); disp(B); disp('C'); disp(C); disp('D'); disp(D);
fprintf('Error de Jacobianos A y B: %.3e, %.3e\n', ...
    norm(A-A_num,inf),norm(B-B_num,inf));
assert(norm(A-A_num,inf)<1e-6 && norm(B-B_num,inf)<1e-6, ...
    'Revisar la linealizacion.');
rango_ctr = rank(ctrb(A,B));
rango_obs = rank(obsv(A,C));
fprintf('Rango controlable: %d. Rango observable: %d.\n',rango_ctr,rango_obs);
assert(rango_ctr==4 && rango_obs==4,'Revisar la realizacion del modelo.');
disp('Polos de la planta'); disp(eig(A));

%% 2. LQR. Escalas iniciales de diseno, no limites de actuador.
x_escala = [10; 10; 30; 30]*rad;
u_escala = [4; 6];
Qx = diag(1./x_escala.^2);
Ru = diag(1./u_escala.^2);
[F,P_lqr,polos_lqr] = lqr(A,B,Qx,Ru);
Acl_lqr = A-B*F;
fprintf('\n2. LQR\n');
disp('Qx'); disp(Qx); disp('Ru'); disp(Ru);
disp('Ganancia F'); disp(F); disp('Polos A-BF'); disp(polos_lqr);

%% 3. Observador de Kalman continuo, via la ecuacion de Riccati dual
% Ruido de proceso aplicado como perturbacion en ambos torques.
% Qw y Rv son intensidades continuas supuestas para el diseno.
Bw = B;
Qw = diag([0.30; 0.30].^2);
Rv = diag(([0.20; 0.20]*rad).^2);
W = Bw*Qw*Bw.';
[Ldual,P_kf,polos_kf] = lqr(A.',C.',W,Rv);
L = Ldual.';
Ak = A-B*F-L*C;
% K(s) va en una realimentacion negativa: delta_tau = -K(s)*delta_y.
K = ss(Ak,L,F,zeros(2));
% Estado del lazo completo z = [delta_x; delta_x_estimado].
A_lqg = [A, -B*F; L*C, Ak];
polos_lqg = eig(A_lqg);
fprintf('\n3. KALMAN Y LQG\n');
disp('Qw'); disp(Qw); disp('Rv'); disp(Rv);
disp('Ganancia L'); disp(L); disp('Polos A-LC'); disp(polos_kf);
disp('Polos del lazo LQG'); disp(polos_lqg);
assert(all(real(polos_lqg)<0),'El lazo LQG no es estable.');

%% 4a. Regulacion: comparar LQR ideal, LQG lineal y LQG no lineal
% Todas las simulaciones parten de la misma desviacion inicial real.
t = (0:0.005:8).';
x0 = [4; -4; 0; 0]*rad;
xhat0 = zeros(4,1);
z0 = [x0; xhat0];
LQR_reg = ss(Acl_lqr,zeros(4,1),eye(4),zeros(4,1));
LQG_reg = ss(A_lqg,zeros(8,1),eye(8),zeros(8,1));
x_lqr = initial(LQR_reg,x0,t);
z_lin = initial(LQG_reg,z0,t);
opt = odeset('RelTol',1e-8,'AbsTol',1e-10,'MaxStep',0.01);
[~,z_nl] = ode45(@(tt,z) lazo_no_lineal(z,xe,tau_e,A,B,C,F,L,zeros(2,1), ...
    zeros(2,1)),t,z0,opt);
x_nl = z_nl(:,1:4);
xhat_nl = z_nl(:,5:8);
q_lqr = (x_lqr(:,1:2)+qe.')/rad;
q_lin = (z_lin(:,1:2)+qe.')/rad;
q_nl = (x_nl(:,1:2)+qe.')/rad;
tau_lqr = -x_lqr*F.' + tau_e.';
tau_nl = -xhat_nl*F.' + tau_e.';
figure('Name','Regulacion alrededor del equilibrio');
for k = 1:2
    subplot(2,2,k);
    plot(t,q_lqr(:,k),'--',t,q_lin(:,k),':',t,q_nl(:,k),'-', ...
         t,ones(size(t))*qe(k)/rad,'k:','LineWidth',1.2);
    grid on; xlabel('Tiempo [s]'); ylabel(sprintf('q_%d [grados]',k));
    legend('LQR lineal','LQG lineal','LQG no lineal','Equilibrio','Location','best');
end
subplot(2,2,3);
plot(t,x_nl(:,3:4)/rad,t,xhat_nl(:,3:4)/rad,'--','LineWidth',1.2);
grid on; xlabel('Tiempo [s]'); ylabel('Velocidad [grados/s]');
legend('dq_1','dq_2','dq_1 estimada','dq_2 estimada','Location','best');
subplot(2,2,4);
plot(t,tau_nl,t,tau_lqr,'--','LineWidth',1.2);
grid on; xlabel('Tiempo [s]'); ylabel('Torque total [N*m]');
legend('tau_1 LQG','tau_2 LQG','tau_1 LQR','tau_2 LQR','Location','best');
fprintf('\n4a. REGULACION\n');
fprintf('Error final de posicion no lineal [grados]: %.4g, %.4g\n', ...
    x_nl(end,1:2)/rad);
fprintf('Pico de torque total no lineal [N*m]: %.4g, %.4g\n', ...
    max(abs(tau_nl),[],1));

%% 4b. Seguimiento local: precompensador de referencia y ruido de prueba
% Nbar da ganancia estatica unitaria de referencia en el modelo lineal.
% Para este ensayo r es un incremento de angulo respecto de qe.
Gdc = -C*(Acl_lqr\B);
Nbar = Gdc\eye(2);
B_ref = [B*Nbar; B*Nbar];
LQG_ref = ss(A_lqg,B_ref,[C,zeros(2,4)],zeros(2));
ref_casos = [3 0; 0 3]*rad;
% Ruido sintetico reproducible, separado de las intensidades de diseno.
ruido = @(tt) rad*[0.10*sin(2*pi*4*tt)+0.05*sin(2*pi*9*tt);
                  0.10*sin(2*pi*5*tt)+0.05*sin(2*pi*11*tt)];
figure('Name','Seguimiento por articulacion');
for canal = 1:2
    r = ref_casos(:,canal);
    ref = repmat(r.',numel(t),1);
    q_ref_lin = (lsim(LQG_ref,ref,t)+qe.')/rad;
    [~,z_ref] = ode45(@(tt,z) lazo_no_lineal(z,xe,tau_e,A,B,C,F,L, ...
        Nbar*r,ruido(tt)),t,zeros(8,1),opt);
    q_ref_nl = (z_ref(:,1:2)+qe.')/rad;
    for salida = 1:2
        subplot(2,2,2*(salida-1)+canal);
        plot(t,q_ref_lin(:,salida),t,q_ref_nl(:,salida),'--', ...
             t,ones(size(t))*(qe(salida)+r(salida))/rad,'k:','LineWidth',1.2);
        grid on; xlabel('Tiempo [s]'); ylabel(sprintf('q_%d [grados]',salida));
        title(sprintf('Escalon de 3 grados en q_%d',canal));
        legend('Lineal','No lineal con ruido','Referencia','Location','best');
    end
end

%% 4c. Valores singulares de Gn*K, S y T medidos en la salida
Lo = Gn*K;
omega = logspace(-2,3,800); % rad/s. Se evita evaluar s=0.
Lojw = freqresp(Lo,omega);
sigLo = zeros(numel(omega),2);
sigS = zeros(numel(omega),2);
sigT = zeros(numel(omega),2);
I2 = eye(2);
for k = 1:numel(omega)
    Lw = Lojw(:,:,k);
    Sw = (I2+Lw)\I2;
    Tw = Lw*Sw;
    sigLo(k,:) = svd(Lw).';
    sigS(k,:) = svd(Sw).';
    sigT(k,:) = svd(Tw).';
end
figure('Name','Valores singulares del lazo LQG');
curvas = {sigLo,sigS,sigT};
titulos = {'Lazo abierto G_n K','Sensibilidad S_o','Sensibilidad complementaria T_o'};
for k = 1:3
    subplot(3,1,k);
    semilogx(omega,20*log10(max(curvas{k},realmin)),'LineWidth',1.2);
    grid on; title(titulos{k}); xlabel('Frecuencia [rad/s]'); ylabel('Magnitud [dB]');
    legend('sigma maxima','sigma minima','Location','best');
end
[Ms,indS] = max(sigS(:,1));
[Mt,indT] = max(sigT(:,1));
fprintf('\n4c. FRECUENCIA, PICOS APROXIMADOS SOBRE LA MALLA\n');
fprintf('Ms = %.3f (%.2f dB) en %.3f rad/s\n',Ms,20*log10(Ms),omega(indS));
fprintf('Mt = %.3f (%.2f dB) en %.3f rad/s\n',Mt,20*log10(Mt),omega(indT));

%% Funciones locales
function dx = dinamica(x,tau)
qdd = puma2dof(x(1),x(2),x(3),x(4),tau(1),tau(2));
dx = [x(3:4); qdd];
end

function dz = lazo_no_lineal(z,xe,tau_e,A,B,C,F,L,u_ref,v)
dx = z(1:4);
dxhat = z(5:8);
du = -F*dxhat + u_ref;
y = C*dx + v;
xdot = dinamica(xe+dx,tau_e+du);
xhatdot = A*dxhat+B*du+L*(y-C*dxhat);
dz = [xdot; xhatdot];
end
