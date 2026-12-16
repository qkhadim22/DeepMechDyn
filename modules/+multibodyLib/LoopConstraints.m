function [C,Cz,Gzdz] = LoopConstraints(Bodies,dz,joints,T)

% Loop-closure constraints of the cut joints in relative joint coordinates
%   C    = 0              position constraints
%   Cz                    Jacobian dC/dz
%   Gzdz                  velocity-dependent term, d(Cz)/dt*dz
%
% Inputs
%   Bodies : output of RecursiveKinematics (R, phi, dphi, Rd, d, e)
%   dz     : relative joint velocities (nz x 1), [] -> Gzdz is not computed
%   joints : cut joints, type, ibody, jbody, bar_ibody, bar_jbody
%            (bar_ibody, bar_jbody: joint point from center of mass, in body frame)
%   T      : path matrix (3nb x 3nb)
%
% Outputs
%   C      : (2m x 1)
%   Cz     : (2m x nz)
%   Gzdz   : (2m x 1)

nj    = numel(joints);
nz    = size(Bodies.Rd,2);
doVel = ~isempty(dz);

if ~all(strcmp({joints.type},'revolute'))
    error('Only revolute cut joints are implemented');
end

C    = zeros(2*nj,1);
Cz   = zeros(2*nj,nz);
Gzdz = zeros(2*nj,1);

for k = 1:nj
    rows = 2*(k-1)+1:2*k;
    [ri,Czi,Gi] = bodyTerms(Bodies,T,joints(k).ibody,joints(k).bar_ibody,doVel);
    [rj,Czj,Gj] = bodyTerms(Bodies,T,joints(k).jbody,joints(k).bar_jbody,doVel);
    C(rows)     = -ri  + rj;
    Cz(rows,:)  = -Czi + Czj;
    Gzdz(rows)  = -Gi  + Gj;
end

if ~doVel
    Gzdz = [];
end
end


%% Position, Jacobian and velocity term of a joint point on body b
%   L*D_b = [I  I_til*r],  r = global position of the point
function [r,Cz_b,G_b] = bodyTerms(Bodies,T,b,ubar,doVel)
idx  = 3*(b-1)+1:3*b;
cb   = cos(Bodies.phi(b));
sb   = sin(Bodies.phi(b));
Au   = [cb*ubar(1) - sb*ubar(2);
        sb*ubar(1) + cb*ubar(2)];
r    = Bodies.R(:,b) + Au;
LD   = [1 0 -r(2);
        0 1  r(1)];
Tb   = T(idx,:);
Cz_b = LD*(Tb*Bodies.Rd);

G_b  = [0;0];
if doVel
    G_b = -Bodies.dphi(b)^2*Au + LD*(Tb*Bodies.d + Bodies.e(idx));
end
end
