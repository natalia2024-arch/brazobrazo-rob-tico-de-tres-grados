function d=parametros_dinamicos_robot3r(p,J0,mp)
% EJEMPLO ILUSTRATIVO de barras uniformes, no identificacion del prototipo.
% m2 y m3 usan masas pesadas, pero su distribucion uniforme es SUPUESTA.
% J0 debe indicarse explicitamente: inercia equivalente de cuerpos solo-base.
% mp: masa puntual SUPUESTA en la referencia terminal, kg.
if nargin<2,error('Indique J0 explicitamente; el ejemplo usa 5e-4 kg*m^2.');end
if nargin<3,mp=0;end
assert(isscalar(J0)&&isreal(J0)&&isfinite(J0)&&J0>0);
assert(isscalar(mp)&&isreal(mp)&&isfinite(mp)&&mp>=0);
d.etiqueta='barras_ilustrativas_no_identificadas';
d.J0=J0;d.m2=1.070;d.m3=0.300;d.mp=mp;d.g=9.81;
d.masa_pedestal_pesada=0.880; % METADATO: no se introduce como masa movil.
% Cuerpo 2: barra entre S y E; coordenadas del COM respecto al marco 2 en E.
ell=[p.a2;0;p.delta32];
d.r2=-ell/2;
d.I2=(d.m2/12)*((ell.'*ell)*eye(3)-ell*ell.');
% Cuerpo 3: barra equivalente entre E y PT, marco 3 con origen en E.
d.r3=[p.LT/2;0;0];
d.I3=(d.m3*p.LT^2/12)*diag([0,1,1]);
d.rp=[p.LT;0;0]; % COM de carga puntual supuesto en PT.
d.Bv=zeros(3);   % Friccion no identificada: no se inventa un valor.
% No se agrega de nuevo la masa del SG90: ya esta dentro de m3.
% No se incluyen inercias relativas de rotores, elasticidad o perdidas de caja.
end
