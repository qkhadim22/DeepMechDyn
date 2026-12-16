function [M_bar,Q_bar] = BodyDynamics(Bodies,bodies,param_bod)

% Mass matrix and force vector of the open-loop tree in Cartesian body coordinates (Eqs. 8-10)
%
% Inputs
%   Bodies    : output of RecursiveKinematics (D, e)
%   bodies    : m, J per body
%   param_bod : type (1 x nb) body type, "rigid" or "flexible"
%               g    gravity
%
% Outputs
%   M_bar     : D'*M*D blocks (3nb x 3nb)
%   Q_bar     : D'*(Qg - M*e), gravity and velocity terms (3nb x 1)

nb    = numel(bodies);
M_bar = zeros(3*nb,3*nb);
Q_bar = zeros(3*nb,1);

for i = 1:nb
    idx = 3*(i-1)+1:3*i;
    switch param_bod.type(i)
        case "rigid"
            [M_bar(idx,idx),Q_bar(idx)] = rigidBody(Bodies.D(idx,idx),Bodies.e(idx),bodies(i),param_bod.g);
        case "flexible"
            error('Flexible bodies are not implemented yet');
        otherwise
            error('Unknown body type: %s', param_bod.type(i));
    end
end
end


%% Rigid body
function [M_i,Q_i] = rigidBody(D_i,e_i,body,g)
Mi  = diag([body.m body.m body.J]);
Qgi = [0; -body.m*g; 0];

M_i = D_i'*Mi*D_i;
Q_i = D_i'*(Qgi - Mi*e_i);
end
