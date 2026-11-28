function exportar_paso6(r,carpeta)
if ~exist(carpeta,'dir'),mkdir(carpeta);end
for c=1:3
 M=[r.t(:),r.tau(:,:,c)',r.tauM(:,:,c)',r.tauC(:,:,c)',r.tauG(:,:,c)', ...
    r.K(c,:)',r.U(c,:)',r.E(c,:)',r.potencia(c,:)'];
 cab={'t_s','tau1_Nm','tau2_Nm','tau3_Nm','tauM1_Nm','tauM2_Nm','tauM3_Nm', ...
  'tauC1_Nm','tauC2_Nm','tauC3_Nm','tauG1_Nm','tauG2_Nm','tauG3_Nm', ...
  'K_J','U_J','energia_J','potencia_W'};
 nombre=sprintf('torques_mp%03d.csv',round(1000*r.cargas(c)));
 writetable(array2table(M,'VariableNames',cab),fullfile(carpeta,nombre));
end
end
