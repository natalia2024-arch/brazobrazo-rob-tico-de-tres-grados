function dibujar_robot3r(q,p)
% Dibujo matematico del escenario elegido; no es una validacion del CAD.
[~,s]=fk_robot3r(q,p);
figure('Color','w'); hold on; grid on; axis equal; view(42,24);
plot3([0 s.O1(1)],[0 s.O1(2)],[0 s.O1(3)],'k-','LineWidth',3);
P=[s.S s.E s.PT];
plot3(P(1,:),P(2,:),P(3,:),'-o','LineWidth',3,'MarkerSize',6);
D=[s.O1 s.S s.Q];
plot3(D(1,:),D(2,:),D(3,:),'k--','LineWidth',1.5);
M={eye(4),s.T01,s.T02,s.T03,[s.R s.PT;0 0 0 1]};
nombres={'0','1','2','3','T'}; colores={'r','g','b'};
for k=1:numel(M)
    F=M{k}; o=F(1:3,4);
    if k==4, largo=0.027; else, largo=0.040; end
    for j=1:3
        v=largo*F(1:3,j);
        quiver3(o(1),o(2),o(3),v(1),v(2),v(3),0,colores{j},'LineWidth',1);
    end
    if k~=4, text(o(1),o(2),o(3)+0.012,[' {' nombres{k} '}']); end
end
text(s.E(1),s.E(2),s.E(3)-0.020,'{2} y {3}: origen comun');
xlabel('x_0 [m]'); ylabel('y_0 [m]'); zlabel('z_0 [m]');
title(sprintf('Escenario propuesto: delta38=%+.0f mm, delta32=%+.0f mm', ...
      1000*p.delta38,1000*p.delta32));
hold off;
end
