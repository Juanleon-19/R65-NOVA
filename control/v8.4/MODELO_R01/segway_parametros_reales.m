function P = segway_parametros_reales(escenario)
% R01, unidades SI. Requiere indicar el escenario de inventario.
assert(nargin==1,'Indica el escenario, por ejemplo IMU_inferior_nominal.');
root=fileparts(mfilename('fullpath'));
raw=load(fullfile(root,'segway_parametros_reales.mat'),'P');
P=raw.P;
assert(isfield(P.scenarios,escenario),'Escenario desconocido: %s',escenario);
P.scenario=escenario;
P.mech=P.scenarios.(escenario);
P.r_sim_m=[P.geometry.wheels.L.radius_CAD_m;P.geometry.wheels.R.radius_CAD_m];
P.g_m_s2=9.80665;
P.x_ruedas_m=[P.geometry.wheels.L.center_m(1);P.geometry.wheels.R.center_m(1)];
c=P.mech.A.com_m;
P.theta_eq_rad=atan2(-c(3),c(2));
end
