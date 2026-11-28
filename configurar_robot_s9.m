function S9=configurar_robot_s9(controlador,escenario,ruidoMedicion,ruidoProceso)
% Parametros para crear/cambiar una simulacion. Sin hardware ni GUI externa.
if nargin<1,controlador='PID';end
if nargin<2,escenario='trayectoria';end
if nargin<3,ruidoMedicion=false;end
if nargin<4,ruidoProceso=false;end
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'modelo_base'),fullfile(root,'bloques'));
names={'PID','LQR','LQG'};idx=find(strcmpi(controlador,names),1);
assert(~isempty(idx),'Elija PID, LQR o LQG.');
assert(any(strcmpi(escenario,{'trayectoria','regulacion'})), ...
 'Elija trayectoria o regulacion.');
[p,d,c]=configurar_paso7();m=disenar_paso8(linealizar_paso8());
T=readtable(fullfile(root,'datos','referencias.csv'));
N=readmatrix(fullfile(root,'datos','ruidos.csv'));
W=readmatrix(fullfile(root,'datos','ruido_torque.csv'));
qb=[0;45;-90]*pi/180;
if strcmpi(escenario,'trayectoria')
 t=T.t_s;qr=[T.q1_rad,T.q2_rad,T.q3_rad];
 qdr=[T.qd1_rad_s,T.qd2_rad_s,T.qd3_rad_s];xInit=[qb;zeros(3,1)];
else
 t=(0:800)'*c.Ts;qr=repmat(qb',numel(t),1);qdr=zeros(numel(t),3);
 xInit=[qb+[3;-3;2]*pi/180;zeros(3,1)];
end
S9=struct;S9.controlador=names{idx};S9.modo=idx;S9.escenario=char(escenario);
S9.Ts=c.Ts;S9.pasoSolver=.005;S9.tFinal=t(end);
S9.q0=qb;S9.x0=[qb;zeros(3,1)];S9.xInit=xInit;
S9.pidInit=[zeros(3,1);xInit(1:3);zeros(3,1)];
S9.tau0=m.G;S9.tauMax=c.lim;S9.limites=[p.qmin,p.qmax];
S9.Fd=m.Fd;S9.Nd=m.Nd;
S9.Aobs=m.Ad-m.Ld*m.C;S9.Bobs=[m.Bd,m.Ld];
S9.Cobs=eye(6);S9.Dobs=zeros(6,6);
S9.planta=[p.a2;p.LT;p.delta38;p.delta32;d.m2;d.m3;d.J0;d.mp;d.g];
P=d.g*p.a2*(d.m2/2+d.m3+d.mp);Q=d.g*p.LT*(d.m3/2+d.mp);
S9.pid=[c.Ts;c.tf;c.Tt;c.Kp;c.Ki;c.Kd;c.lim;P;Q];
S9.refQ=[t,qr];S9.refV=[t,qdr];
S9.ruidoY=[t,double(ruidoMedicion)*N(1:numel(t),2:4)];
S9.ruidoTau=[t,double(ruidoProceso)*W(1:numel(t),2:4)];
S9.ruidoMedicion=logical(ruidoMedicion);S9.ruidoProceso=logical(ruidoProceso);
S9.nota='Barras ilustrativas, J0 supuesto, torques articulares ideales. No hardware.';
end
