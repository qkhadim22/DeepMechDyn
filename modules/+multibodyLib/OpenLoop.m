function [M1,Q1] = OpenLoop(Bodies,M_bar,Q_bar,T)

% Equations of motion of the open-loop tree in relative joint coordinates (Eqs. 11-12)
%   M1*ddz = Q1
%
% Inputs
%   Bodies : output of RecursiveKinematics (Rd, d)
%   M_bar  : mass matrix in Cartesian body coordinates (3nb x 3nb)
%   Q_bar  : force vector in Cartesian body coordinates (3nb x 1)
%   T      : path matrix (3nb x 3nb)
%
% Outputs
%   M1     : M' = Rd'*T'*M_bar*T*Rd (nz x nz)
%   Q1     : Q' = Rd'*T'*(Q_bar - M_bar*T*d) (nz x 1)

TRd = T*Bodies.Rd;

M1  = TRd'*M_bar*TRd;
Q1  = TRd'*(Q_bar - M_bar*T*Bodies.d);
end
