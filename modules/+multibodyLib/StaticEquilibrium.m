function [F,s] = StaticEquilibrium(z,bodies,joints,actuators,param_bod)

% Actuator forces that keep a closed-loop system in static equilibrium at pose z
%   Rz'*Rd'*T'*(Q_bar + D'*G*F) = 0
%
% Inputs
%   z         : relative joint coordinates satisfying the loop constraints (nz x 1)
%   bodies    : m, J per body
%   joints    : cut joints
%   actuators : point-to-point elements, see ActuatorForce
%   param_bod : parent, type, ubar_joint, ubar_cm, T, g, nz, Index_ind, Index_dep
%
% Outputs
%   F         : actuator forces along i->j (na x 1)
%   s         : actuator lengths (na x 1)

dz          = zeros(param_bod.nz,1);
Bodies      = multibodyLib.RecursiveKinematics(z,dz,[],param_bod);
[~,Q_bar]   = multibodyLib.BodyDynamics(Bodies,bodies,param_bod);
[~,Cz]      = multibodyLib.LoopConstraints(Bodies,[],joints,param_bod.T);
[s,~,G]     = multibodyLib.ActuatorForce(Bodies,actuators);

Rz  = zeros(param_bod.nz,numel(param_bod.Index_ind));
Rz(param_bod.Index_ind,:) = eye(numel(param_bod.Index_ind));
Rz(param_bod.Index_dep,:) = -Cz(:,param_bod.Index_dep)\Cz(:,param_bod.Index_ind);

P   = Rz'*Bodies.Rd'*param_bod.T';
F   = -(P*Bodies.D'*G) \ (P*Q_bar);
end
