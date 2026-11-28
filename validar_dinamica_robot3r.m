function validar_dinamica_robot3r(d)
% Validacion de consistencia de los parametros, no calibracion fisica.
assert(all(isfinite([d.m2,d.m3,d.mp,d.J0,d.g]))&&d.m2>0&&d.m3>0 ...
       &&d.mp>=0&&d.J0>0&&d.g>0);
for nombre={'r2','r3','rp'}
    r=d.(nombre{1});assert(isreal(r)&&numel(r)==3&&all(isfinite(r(:))));
end
for nombre={'I2','I3'}
    I=d.(nombre{1});assert(isequal(size(I),[3,3])&&isreal(I)&&all(isfinite(I(:))));
    assert(norm(I-I.','fro')<1e-12,'El tensor debe ser simetrico.');
    e=eig((I+I.')/2);assert(min(e)>-1e-12,'Inercia no semidefinida positiva.');
    assert(2*max(e)<=sum(e)+1e-12,'Inercias principales no fisicas.');
end
assert(isequal(size(d.Bv),[3,3])&&isreal(d.Bv)&&all(isfinite(d.Bv(:))) ...
 &&norm(d.Bv-d.Bv.','fro')<1e-12&&min(eig(d.Bv))>=-1e-12);
end
