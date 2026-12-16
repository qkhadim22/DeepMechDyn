function Bodies = RecursiveKinematics(z,dz,ddz,param_bod)

% General recursive kinematics of a planar open-loop tree in relative joint coordinates
%
% Inputs
%   z, dz, ddz : relative joint coordinates, velocities, accelerations (nb x 1)
%                dz  = [] -> velocities are not computed
%                ddz = [] -> accelerations are not computed
%   param_bod  : parent      (1 x nb) parent body, 0 = ground, parent(i) < i
%                type        (1 x nb) body type, "rigid" or "flexible"
%                ubar_joint  (2 x nb) parent joint -> joint i, in parent body frame
%                                     (parent = 0: joint position in global frame)
%                ubar_cm     (2 x nb) joint i -> center of mass i, in body i frame
%
% Output (struct Bodies)
%   phi,  dphi,  ddphi : absolute angles, angular velocities, angular accelerations (1 x nb)
%   rj,   drj,   ddrj  : joint positions, velocities, accelerations (2 x nb)
%   R,    dR,    ddR   : center of mass positions, velocities, accelerations (2 x nb)
%   Rd                 : velocity transformation, b_j vectors (3nb x nb)
%   d                  : velocity-dependent acceleration terms, d_j vectors (3nb x 1)
%   D                  : center of mass transformation, D_j blocks (3nb x 3nb)
%   e                  : center of mass acceleration terms, e_j vectors (3nb x 1)

parent  = param_bod.parent;
nb      = numel(parent);
ubj     = param_bod.ubar_joint;
ubc     = param_bod.ubar_cm;

if ~all(param_bod.type == "rigid")
    error('Flexible bodies are not implemented yet');
end

doVel   = ~isempty(dz);
doAcc   = ~isempty(ddz);
if ~doVel, dz  = zeros(nb,1); end
if ~doAcc, ddz = zeros(nb,1); end

phi   = zeros(1,nb);   dphi = zeros(1,nb);   ddphi = zeros(1,nb);
rj    = zeros(2,nb);   drj  = zeros(2,nb);   ddrj  = zeros(2,nb);
R     = zeros(2,nb);   dR   = zeros(2,nb);   ddR   = zeros(2,nb);
Rd    = zeros(3*nb,nb);
d     = zeros(3*nb,1);
D     = zeros(3*nb,3*nb);
e     = zeros(3*nb,1);
A     = zeros(2,2,nb);                        % rotation matrices of the bodies

for i = 1:nb
    p = parent(i);

    %% Joint i: angles and position from the parent
    if p == 0
        dphi_p   = 0;
        phi(i)   = z(i);
        dphi(i)  = dz(i);
        ddphi(i) = ddz(i);
        rj(:,i)  = ubj(:,i);
    else
        dphi_p   = dphi(p);
        u        = A(:,:,p)*ubj(:,i);                    % A_p*ubar_joint
        phi(i)   = phi(p)   + z(i);
        dphi(i)  = dphi(p)  + dz(i);
        ddphi(i) = ddphi(p) + ddz(i);
        rj(:,i)  = rj(:,p)  + u;
        if doVel
            drj(:,i)  = drj(:,p)  + dphi(p)*[-u(2); u(1)];
        end
        if doAcc
            ddrj(:,i) = ddrj(:,p) + ddphi(p)*[-u(2); u(1)] - dphi(p)^2*u;
        end
    end

    %% Center of mass i
    A(:,:,i) = multibodyLib.RotationUtils("planar",phi(i));
    u        = A(:,:,i)*ubc(:,i);                        % A_i*ubar_cm
    R(:,i)   = rj(:,i) + u;
    if doVel
        dR(:,i)  = drj(:,i)  + dphi(i)*[-u(2); u(1)];
    end
    if doAcc
        ddR(:,i) = ddrj(:,i) + ddphi(i)*[-u(2); u(1)] - dphi(i)^2*u;
    end

    %% Velocity transformation (b_j) and acceleration terms (d_j)
    k                  = 3*(i-1);
    Rd(k+1:k+3,i)      = [rj(2,i); -rj(1,i); 1];
    d(k+1:k+2)         = -rj(:,i)*(dphi_p^2 - dphi(i)^2);

    %% Center of mass transformation (D_j) and acceleration term (e_j)
    D(k+1:k+3,k+1:k+3) = [1 0 -R(2,i);
        0 1  R(1,i);
        0 0  1     ];
    e(k+1:k+2)         = -dphi(i)^2*R(:,i);
end

Bodies.phi = phi;   Bodies.dphi = dphi;   Bodies.ddphi = ddphi;
Bodies.rj  = rj;    Bodies.drj  = drj;    Bodies.ddrj  = ddrj;
Bodies.R   = R;     Bodies.dR   = dR;     Bodies.ddR   = ddR;
Bodies.Rd  = Rd;    Bodies.d    = d;
Bodies.D   = D;     Bodies.e    = e;
end