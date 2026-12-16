function [s,ds,G] = ActuatorForce(Bodies,actuators)

% Length, length rate and unit generalized force of point-to-point elements
%
% Inputs
%   Bodies    : output of RecursiveKinematics (R, dR, phi, dphi)
%   actuators : ibody, ubar_i, jbody, ubar_j
%               (ubar: point from center of mass in body frame, body 0 = ground: global point)
%
% Outputs
%   s, ds     : length and length rate (na x 1)
%   G         : unit generalized force in Cartesian body coordinates (3nb x na),
%               a force F along i->j gives Q = G*F

na = numel(actuators);
nb = size(Bodies.R,2);
s  = zeros(na,1);
ds = zeros(na,1);
G  = zeros(3*nb,na);

for k = 1:na
    [ri,dri,Li] = bodyPoint(Bodies,actuators(k).ibody,actuators(k).ubar_i);
    [rj,drj,Lj] = bodyPoint(Bodies,actuators(k).jbody,actuators(k).ubar_j);

    s(k)  = norm(rj-ri);
    e     = (rj-ri)/s(k);
    ds(k) = e'*(drj-dri);

    if actuators(k).ibody > 0
        idx       = 3*(actuators(k).ibody-1)+1:3*actuators(k).ibody;
        G(idx,k)  = G(idx,k) - Li'*e;
    end
    if actuators(k).jbody > 0
        idx       = 3*(actuators(k).jbody-1)+1:3*actuators(k).jbody;
        G(idx,k)  = G(idx,k) + Lj'*e;
    end
end
end


%% Position, velocity and force mapping of a point on body b
function [r,dr,L] = bodyPoint(Bodies,b,ubar)
if b == 0
    r  = ubar;
    dr = [0;0];
    L  = zeros(2,3);
else
    Au = multibodyLib.RotationUtils("planar",Bodies.phi(b))*ubar;
    r  = Bodies.R(:,b) + Au;
    dr = Bodies.dR(:,b) + Bodies.dphi(b)*multibodyLib.RotationUtils("perp",Au);
    L  = [eye(2) multibodyLib.RotationUtils("perp",Au)];
end
end
