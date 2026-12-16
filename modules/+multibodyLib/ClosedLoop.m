function out = ClosedLoop(formulation,varargin)

% Closed-loop problems in relative joint coordinates
%
% Calls
%   out = ClosedLoop("CoordinatesSolve",z_ind,dz_ind,z_dep0,joints,param_bod)
%   out = ClosedLoop("DoubleStep", M1,Q1,C,Cz,Gzdz,dz,param_bod)
%   out = ClosedLoop("Penalty",    M1,Q1,C,Cz,Gzdz,dz,param_bod)
%
% Inputs
%   z_ind, dz_ind : independent coordinates and velocities
%   z_dep0        : initial guess of the dependent coordinates
%   joints        : cut joints (see LoopConstraints)
%   M1, Q1        : open-loop equations of motion, output of OpenLoop
%   C, Cz, Gzdz   : loop-closure constraints, output of LoopConstraints
%   dz            : relative joint velocities (nz x 1)
%   param_bod     : nz, Index_ind, Index_dep, T     (CoordinatesSolve, DoubleStep)
%                   alpha, xi, omega                (Penalty)
%
% Output (struct out)
%   CoordinatesSolve : z, dz, Rz
%   DoubleStep    : ddz_i, Rz, B
%   Penalty       : ddz

switch formulation
    case "CoordinatesSolve"
        [out.z,out.dz,out.Rz] = CoordinatesSolve(varargin{:});
    case "DoubleStep"
        [M1,Q1,~,Cz,Gzdz,~,param_bod] = varargin{:};
        [out.ddz_i,out.Rz,out.B] = DoubleStep(M1,Q1,Cz,Gzdz,param_bod);
    case "Penalty"
        [M1,Q1,C,Cz,Gzdz,dz,param_bod] = varargin{:};
        out.ddz = Penalty(M1,Q1,C,Cz,Gzdz,dz,param_bod);
    otherwise
        error('Unknown formulation: %s', formulation);
end
end


%% Position and velocity problem of the double-step formulation
%   Newton iteration on C(z) = 0 for the dependent coordinates, dz = Rz*dz_ind
function [z,dz,Rz] = CoordinatesSolve(z_ind,dz_ind,z_dep0,joints,param_bod)
AbsErr  = 1e-6;
MaxIter = 100;
Niter   = 0;
ok      = 0;

z     = zeros(param_bod.nz,1);
z_dep = z_dep0;

while ((ok==0)&&(Niter<MaxIter))

    Niter = Niter+1;

    z(param_bod.Index_ind,1) = z_ind;
    z(param_bod.Index_dep,1) = z_dep0;
    Bodies  = multibodyLib.RecursiveKinematics(z,[],[],param_bod);
    [CC,Cz] = multibodyLib.LoopConstraints(Bodies,[],joints,param_bod.T);
    Cz_d    = Cz(:,param_bod.Index_dep);
    if (max(abs(CC))<AbsErr)
        ok = 1;
    end

    z_dep  = z_dep0-Cz_d\CC;
    z_dep0 = z_dep;

end

z(param_bod.Index_ind,1) = z_ind;
z(param_bod.Index_dep,1) = z_dep;
Bodies = multibodyLib.RecursiveKinematics(z,[],[],param_bod);
[~,Cz] = multibodyLib.LoopConstraints(Bodies,[],joints,param_bod.T);

Rz = VelocityTransformation(Cz,param_bod);
dz = Rz*dz_ind;
end


%% Double-step semi-recursive formulation (Eqs. 13-17)
function [ddz_i,Rz,B] = DoubleStep(M1,Q1,Cz,Gzdz,param_bod)
[Rz,Czd] = VelocityTransformation(Cz,param_bod);

B   = zeros(param_bod.nz,1);
B(param_bod.Index_dep)    = -Czd\Gzdz;

M2    = Rz'*M1*Rz;                 % M''
Q2    = Rz'*(Q1 - M1*B);           % Q''
ddz_i = M2\Q2;
end


%% Velocity transformation dz = Rz*dz_ind
function [Rz,Czd] = VelocityTransformation(Cz,param_bod)
Czd = Cz(:,param_bod.Index_dep);
Czi = Cz(:,param_bod.Index_ind);

Rz  = zeros(param_bod.nz,numel(param_bod.Index_ind));
Rz(param_bod.Index_ind,:) = eye(numel(param_bod.Index_ind));
Rz(param_bod.Index_dep,:) = -Czd\Czi;
end


%% Penalty formulation
%   (M1 + Cz'*alpha*Cz)*ddz = Q1 - Cz'*alpha*(Gzdz + 2*xi*omega*dC + omega^2*C)
function ddz = Penalty(M1,Q1,C,Cz,Gzdz,dz,param_bod)
alpha = param_bod.alpha;
xi    = param_bod.xi;
omega = param_bod.omega;
dC    = Cz*dz;

ddz   = (M1 + Cz'*alpha*Cz) \ (Q1 - Cz'*alpha*(Gzdz + 2*xi*omega*dC + omega^2*C));
end
