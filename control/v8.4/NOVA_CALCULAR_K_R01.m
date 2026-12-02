function [K,info]=NOVA_CALCULAR_K_R01(pesosQ,pesosR,modo)
% Calcula K LQR discreto a partir del modelo fisico R01 y masa medida.
% Entrada u: PAR EN SALIDA DE REDUCTOR [tauL;tauR] (Nm), NO PWM.
% Estado [s;pitch;yaw;ds;dpitch;dyaw] en unidades SI.
% Necesita Control System Toolbox y MODELO_R01 en la misma carpeta.
if nargin<3,modo='equilibrio';end
modo=lower(char(modo));
if ~ismember(modo,{'equilibrio','posicion'}),error('Modo no valido');end
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'MODELO_R01'));
q=pesosQ(:); r=pesosR(:);
validateattributes(q,{'numeric'},{'vector','numel',6,'finite','real','nonnegative'});
validateattributes(r,{'numeric'},{'vector','numel',2,'finite','real','positive'});
if any(q>1e5)||any(r>1e5),error('Pesos Q/R fuera del rango de esta HMI.');end
P=segway_parametros_reales('IMU_inferior_nominal');
% Mismas hipotesis de ajuste de masa utilizadas en los ensayos anteriores.
mA=0.9623-2*0.0327;
P.mech.A=escala(P.mech.A,mA);
P.mech.L=escala(P.mech.L,0.0327);
P.mech.R=escala(P.mech.R,0.0327);
P.theta_eq_rad=atan2(-P.mech.A.com_m(3),P.mech.A.com_m(2));
Ts=0.010;
[Ad,Bd,~,A,B]=planta_discreta(P,Ts);
% Escalas de Bryson establecidas previamente (NO son medidas de ruido).
escalas=[0.12; deg2rad(5); deg2rad(18); 0.40; deg2rad(65); deg2rad(90)];
escalaPar=[0.15;0.15];
Q=diag(q./escalas.^2);
R=diag(r./escalaPar.^2);
if rank(ctrb(Ad,Bd))<6,error('Modelo R01 no controlable en la discretizacion actual');end
if strcmp(modo,'equilibrio')
    % Las variables s y yaw son integradores NO REGULADOS intencionalmente.
    % [theta, ds, dtheta, dpsi] es un subsistema cerrado de R01.
    idx=[2 4 5 6];
else
    idx=1:6;
end
AA=Ad(idx,idx);BB=Bd(idx,:);
QQ=Q(idx,idx);
if any(diag(QQ)<=0),error('Los Q de los estados ACTIVOS deben ser >0');end
if rank(ctrb(AA,BB))<numel(idx),error('Subsistema no controlable');end
[Kr,~,p]=dlqr(AA,BB,QQ,R);
K=zeros(2,6);K(:,idx)=Kr;
G1=[AA BB;-Kr zeros(2,2)];
G2=[AA zeros(numel(idx),2) BB;
    -Kr zeros(2,2) zeros(2,2);
    zeros(2,numel(idx)) eye(2) zeros(2,2)];
info=struct('Ts',Ts,'rho0',max(abs(p)),'rho1',max(abs(eig(G1))), ...
    'rho2',max(abs(eig(G2))),'Ad',Ad,'Bd',Bd,'A',A,'B',B, ...
    'Q',Q,'R',R,'pesosQ',q,'pesosR',r,'escalaPar_Nm',escalaPar, ...
    'masas_kg',[mA;0.0327;0.0327], 'modo',modo,'indicesActivos',idx); 
end

function q=escala(q,m)
% Escala aproximada de inercia, asumiendo mismo centro de masa y geometria.
fac=m/q.mass_kg;
q.mass_kg=m;
q.I_com_kg_m2=q.I_com_kg_m2*fac;
c=q.com_m(:);
q.I_origin_kg_m2=q.I_com_kg_m2+m*(dot(c,c)*eye(3)-c*c.');
if isfield(q,'J_giro_X_kg_m2')
    q.J_giro_X_kg_m2=q.J_giro_X_kg_m2*fac;
end
if isfield(q,'I_centro_rueda_kg_m2')
    cc=q.com_m(:)-q.centro_rueda_m(:);
    q.I_centro_rueda_kg_m2=q.I_com_kg_m2+m*(dot(cc,cc)*eye(3)-cc*cc.');
end
end
