function [tau,partes]=torque_inverso_robot3r(q,qd,qdd,p,d)
% Torque ARTICULAR ideal, no corriente ni torque directamente en el motor.
assert(numel(qdd)==3&&isreal(qdd)&&all(isfinite(qdd(:))));
[M,C,G,aux]=dinamica_robot3r(q,qd,p,d);qdd=qdd(:);qd=qd(:);
partes=struct('inercia',M*qdd,'velocidad',C*qd,'gravedad',G, ...
             'friccion',d.Bv*qd,'M',M,'C',C,'energia',aux.Etotal);
tau=partes.inercia+partes.velocidad+partes.gravedad+partes.friccion;
end
