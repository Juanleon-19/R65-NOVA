function [dx,aux] = twip_dinamica(~,x,tau,P)
% Estado [s;theta;psi;ds;dtheta;dpsi]. Entradas [tauL;tauR] en N*m.
% s aumenta hacia +Z del CAD. El modelo supone rodadura ideal.
x=x(:);
tau=tau(:);
assert(numel(x)==6 && numel(tau)==2 && all(isfinite([x;tau])));
u=x(4:6);
theta=x(2);
[M4,dM4,c]=coeficientes(theta,P);
idx=2:4;
M=M4(idx,idx);
D=dM4(idx,idx);
px=M4(1,idx)*u;
B=[1./P.r_sim_m(:).'; -1,-1; -P.x_ruedas_m(:).'./P.r_sim_m(:).'];
gradV=-P.mech.A.mass_kg*P.g_m_s2*c(3);
rhs=B*tau-D*u*u(2)+[u(3)*px; .5*u.'*D*u-gradV; -u(1)*px];
du=M\rhs;
dx=[u;du];
if nargout > 1
    aux.M=M;
    aux.dM_dtheta=D;
    aux.B=B;
    aux.omega_ruedas_rad_s=(u(1)-P.x_ruedas_m(:)*u(3))./P.r_sim_m(:);
    aux.omega_rel_salida_rad_s=aux.omega_ruedas_rad_s-u(2);
    aux.energia_J=.5*u.'*M*u+P.mech.A.mass_kg*P.g_m_s2*c(2);
    aux.balance_potencia_W=u.'*M*du+.5*u.'*D*u*u(2)+gradV*u(2)-u.'*B*tau;
end
end

function [M,dM,c]=coeficientes(theta,P)
cs=cos(theta);
sn=sin(theta);
R=[1,0,0;0,cs,-sn;0,sn,cs];
DR=[0,0,0;0,-sn,-cs;0,cs,-sn];
c=R*P.mech.A.com_m(:);
dc=DR*P.mech.A.com_m(:);
ex=[1;0;0]; ey=[0;1;0]; ez=[0;0;1];
W=[zeros(3,2),ex,ey];
H=[ex,ez,cross(ex,c),cross(ey,c)];
DH=[zeros(3,2),cross(ex,dc),cross(ey,dc)];
I=P.mech.A.I_com_kg_m2;
M=P.mech.A.mass_kg*(H.'*H)+W.'*R*I*R.'*W;
dM=P.mech.A.mass_kg*(DH.'*H+H.'*DH)+W.'*(DR*I*R.'+R*I*DR.')*W;
names={'L','R'};
for k=1:2
    wheel=P.mech.(names{k});
    % Los CoM de ruedas se proyectan al eje; simetría axial del tensor.
    h=[0;1;0;-wheel.com_m(1)];
    lateral=[1;0;0;0];
    spin=[0;1;0;-P.x_ruedas_m(k)]/P.r_sim_m(k);
    yaw=[0;0;0;1];
    Iy=.5*(wheel.I_com_kg_m2(2,2)+wheel.I_com_kg_m2(3,3));
    M=M+wheel.mass_kg*(h*h.'+lateral*lateral.')+wheel.J_giro_X_kg_m2*(spin*spin.')+Iy*(yaw*yaw.');
end
end
