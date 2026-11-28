function correcto=limites_s9(x,limites)
%#codegen
correcto=all(isfinite(x)) && all(x(1:3)>=limites(:,1)) && all(x(1:3)<=limites(:,2));
end
