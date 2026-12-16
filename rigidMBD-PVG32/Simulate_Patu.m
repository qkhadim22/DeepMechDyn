function [simData] = Simulate_Patu(Ts, data, param, loadCase)

    % Time: tEnd from the measurement length, Ts chosen by the user
    N              = size(data,2);
    tspan          = (0:N-1)*Ts;
    [bodies,joints,pos,param_bod,actuators] = Get_multibody_Patu(loadCase);

    % Initial state: pose from measured s2, pressures from static equilibrium
    [x0, z_dep0, z2_0] = InitialState(data, bodies, joints, pos, actuators, param, param_bod);
    y              = zeros(8,N);   y(:,1)  = x0(1:8);     % [z1; z2; dz1; dz2; ph1; ph2; ph3; ph4]
    xf             = zeros(2,N);   xf(:,1) = x0(9:10);    % filtered valve inputs
    Uv             = zeros(2,N);                          % valve inputs used in each step

    % Inputs on the simulation time grid
    U              = data(11:13,:);
    p_P            = U(3,:);
    Uv(:,1)        = U(1:2,1);

%% Simulation
z_dep_prev = z_dep0;                                      % warm start for the position problem
tSim       = tic;
for k = 2:N
    dU             = (U(1:2,k-1) - xf(:,k-1))/param.tau;  % first-order valve input filter
    xf(:,k)        = xf(:,k-1) + Ts*dU;
    Uv(:,k)        = U(1:2,k-1) + Ts*dU;
    optionalVec    = [Uv(:,k); p_P(k); param.p_t];

    y(:,k)         = integratorsLib.Rk4(@eom, Ts, tspan(k), y(:,k-1));
end
simData.simTime = toc(tSim);                              % integration time only

%% Post-processing: cylinder outputs at the measurement samples
iOut       = 1:N;
Z          = zeros(14,numel(iOut));
z_dep_prev = z_dep0;
for j = 1:numel(iOut)
    k              = iOut(j);
    optionalVec    = [Uv(:,k); p_P(k); param.p_t];
    Z(:,j)         = outputs(tspan(k), y(:,k));
end


%% Equations of motion, y and dy: 8 x 1
function dy = eom(t,y)
z_i             = y(1:2);
dz_i            = y(3:4);
p_hyd           = y(5:8);

Coords = multibodyLib.ClosedLoop("CoordinatesSolve",z_i,dz_i,z_dep_prev,joints,param_bod); % Relative coordinates
z_dep_prev = Coords.z(param_bod.Index_dep);

Bodies        = multibodyLib.RecursiveKinematics(Coords.z,Coords.dz,[],param_bod);
[M_bar,Q_bar] = multibodyLib.BodyDynamics(Bodies,bodies,param_bod);

[s,ds,G]      = multibodyLib.ActuatorForce(Bodies,actuators);   % cylinder strokes, rates, force directions
F_h_1         = hydraulicsLib.HydraulicForce(param,p_hyd(1),p_hyd(2),s(1),ds(1),1);
F_h_2         = hydraulicsLib.HydraulicForce(param,p_hyd(3),p_hyd(4),s(2),ds(2),2);

[pA1_dot,pB1_dot] = hydraulicsLib.dp_double_acting(t,param, s(1),ds(1),p_hyd(1),p_hyd(2),optionalVec(1), 1);
[pA2_dot,pB2_dot] = hydraulicsLib.dp_double_acting(t,param, s(2),ds(2),p_hyd(3),p_hyd(4),optionalVec(2), 2);

Qhy_bar       = Bodies.D'*(G*[F_h_1; F_h_2]);
[M1,Q1]       = multibodyLib.OpenLoop(Bodies,M_bar,Q_bar+Qhy_bar,param_bod.T);
[C,Cz,Gzdz]   = multibodyLib.LoopConstraints(Bodies,Coords.dz,joints,param_bod.T);
Sol           = multibodyLib.ClosedLoop("DoubleStep",M1,Q1,C,Cz,Gzdz,Coords.dz,param_bod);

dy = [dz_i; Sol.ddz_i; pA1_dot; pB1_dot; pA2_dot; pB2_dot];
end


%% Cylinder outputs at a saved state (post-processing only)
function Z = outputs(t,y)
p_hyd  = y(5:8);
Coords = multibodyLib.ClosedLoop("CoordinatesSolve",y(1:2),y(3:4),z_dep_prev,joints,param_bod);
z_dep_prev = Coords.z(param_bod.Index_dep);
Bodies = multibodyLib.RecursiveKinematics(Coords.z,Coords.dz,[],param_bod);
[s,ds] = multibodyLib.ActuatorForce(Bodies,actuators);

[F_h_1,F_mu_1]       = hydraulicsLib.HydraulicForce(param,p_hyd(1),p_hyd(2),s(1),ds(1),1);
[F_h_2,F_mu_2]       = hydraulicsLib.HydraulicForce(param,p_hyd(3),p_hyd(4),s(2),ds(2),2);
[~,~,Be_h1,Be_h2,u1] = hydraulicsLib.dp_double_acting(t,param, s(1),ds(1),p_hyd(1),p_hyd(2),optionalVec(1), 1);
[~,~,Be_h3,Be_h4,u2] = hydraulicsLib.dp_double_acting(t,param, s(2),ds(2),p_hyd(3),p_hyd(4),optionalVec(2), 2);

Z = [1000*[s; ds]; F_mu_1; F_mu_2; F_h_1; F_h_2; Be_h1; Be_h2; Be_h3; Be_h4; u1; u2];
end

y(2,:)               = y(2,:) + (deg2rad(data(2,1)-data(1,1)) - z2_0);    % shift to inclinometer reference

% Output on the measurement grid, so plotting and NRMSE work for any Ts
simData.Time         = tspan(iOut);
simData.states       = [y(:,iOut); xf(:,iOut)];
simData.Hycyls       = Z;

end
