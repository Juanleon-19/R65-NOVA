function [A,B,x0] = linealizar_twip(P)
% Jacobiano analítico en equilibrio vertical, sin velocidad y con par cero.
x0=[0;P.theta_eq_rad;0;0;0;0];
[~,aux]=twip_dinamica(0,x0,[0;0],P);
c=P.mech.A.com_m;
k=P.mech.A.mass_kg*P.g_m_s2*hypot(c(2),c(3));
A=[zeros(3),eye(3);zeros(3,6)];
A(4:6,2)=aux.M\[0;k;0];
B=[zeros(3,2);aux.M\aux.B];
end
