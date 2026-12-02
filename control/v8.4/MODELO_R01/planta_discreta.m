function [Ad,Bd,x0,A,B] = planta_discreta(P,Ts)
% ZOH exacta, válida con integradores y sin Control System Toolbox.
validateattributes(Ts,{'numeric'},{'scalar','real','finite','positive'});
[A,B,x0]=linealizar_twip(P);
E=expm(Ts*[A,B;zeros(2,8)]);
Ad=E(1:6,1:6);
Bd=E(1:6,7:8);
end
