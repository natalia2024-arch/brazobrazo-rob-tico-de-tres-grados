function validar_robot_s9()
% Pruebas para ejecutar en MATLAB/Simulink R2026b, no realizadas aqui.
root=fileparts(mfilename('fullpath'));addpath(root,fullfile(root,'bloques'),fullfile(root,'modelo_base'));
S9=configurar_robot_s9('PID','regulacion');[p,d,c]=configurar_paso7();
rng(912026,'twister');err=0;
for k=1:100
 x=[p.qmin+(p.qmax-p.qmin).*rand(3,1);randn(3,1)];u=randn(3,1);
 [M,v,G]=barras_analitico_robot3r(x(1:3),x(4:6),p,d);
 esperado=[x(4:6);M\(u-v-G)];actual=derivada_planta_s9(x,u,S9.planta);
 err=max(err,norm(esperado-actual));
end
assert(err<1e-9,'La planta incrustada difiere del modelo del paso 6.');
s=[zeros(3,1);S9.xInit(1:3);zeros(3,1)];
% Comparacion independiente del PID, incluida saturacion y estado integral.
old=struct('z',s(1:3),'prev',s(4:6),'vf',s(7:9));
qr=[.5;-.8;1.1];qdr=zeros(3,1);y=S9.xInit(1:3);
[tau,snew]=pid_discreto_s9(qr,qdr,y,s,S9.pid);
[u,os]=pid_original(qr,qdr,y,old,c,p,d);
assert(norm(tau-u)<1e-12&&norm(snew-[os.z;os.prev;os.vf])<1e-12);
modelo='robot3r_controles_s9';archivo=fullfile(root,[modelo,'.slx']);
if ~isfile(archivo),construir_robot_s9(S9);elseif ~bdIsLoaded(modelo),load_system(archivo);end
ws=get_param(modelo,'ModelWorkspace');original=evalin(ws,'S9');
assert(all(abs(eig(S9.Aobs))<1),'Predictor discreto inestable.');
for k=1:3
 S9.modo=k;
 in=Simulink.SimulationInput(modelo);
 in=in.setVariable('S9',S9,'Workspace',modelo);
 in=in.setModelParameter('StopTime','0.20','ReturnWorkspaceOutputs','on');
 out=sim(in);
 [t,q]=extraer_robot_s9(out,'q_real');[~,u]=extraer_robot_s9(out,'tau_cmd');
 assert(size(q,2)==3&&size(u,2)==3&&abs(t(end)-.20)<1e-8);
 assert(max(abs(u)-S9.tauMax',[],'all')<1e-10);
 assert(max(abs(diff(t)-S9.Ts))<1e-9,'Log no muestreado a 10 ms.');
 fprintf('Control %d: compilacion y 0.20 s de simulacion correctos.\n',k);
end
% SimulationInput restaura las variables: no deja otra seleccion en el SLX.
actual=evalin(ws,'S9');assert(isequal(actual.modo,original.modo));
fprintf('Planta/PID contrastados; error de planta maximo %.3e.\n',err);
disp('Prueba breve pasada en su MATLAB; para validar el ciclo: comparar_robot_s9.');
end

function [u,s]=pid_original(qr,qdr,y,s,c,p,d)
e=qr-y;al=exp(-c.Ts/c.tf);s.vf=al*s.vf+(1-al)*(y-s.prev)/c.Ts;
[~,~,G]=barras_analitico_robot3r(y,zeros(3,1),p,d);
raw=c.Kp.*e+c.Ki.*s.z+c.Kd.*(qdr-s.vf)+G;
u=min(max(raw,-c.lim),c.lim);
s.z=s.z+c.Ts*(e+(u-raw)./(c.Ki*c.Tt));s.prev=y;
end
