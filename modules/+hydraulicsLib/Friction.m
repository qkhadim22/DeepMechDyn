function [F_mu, dzeta] = Friction(param,dots,i,zeta)

% param: Hydraulic parameters
%  dots: Actuator velocity
%     i: Cylinder index
%  zeta: Internal friction states (dynamic models only)
%  F_mu: Hydraulic friction force
% dzeta: Derivatives of internal friction states

if nargin < 4, zeta = []; end
dzeta = [];

switch param.cyl(i).friction
    case "Coulomb"
        F_mu         = Coulomb(param.cyl(i),dots);
    case "BrownMcPhee"
        F_mu         = BrownMcPhee(param.cyl(i),dots);
    case "BengisuAkay"
        F_mu         = BengisuAkay(param.cyl(i),dots);
    case "Dahl"
        [F_mu,dzeta] = Dahl(param.cyl(i),dots,zeta);
    case "LuGre"
        [F_mu,dzeta] = LuGre(param.cyl(i),dots,zeta);
    case "MLuGre"
        [F_mu,dzeta] = MLuGre(param.cyl(i),dots,zeta);
    case "GMS"
        [F_mu,dzeta] = GMS(param.cyl(i),dots,zeta);
    otherwise
        error('Unknown friction model: %s', param.cyl(i).friction);
end
end


%% Static models
function F_mu = Coulomb(cyl,v)                          % Eq. (12)
F_mu = cyl.Fc*tanh(v/cyl.ve);
end

function F_mu = BrownMcPhee(cyl,v)                      % Eq. (13)
F_mu  = (cyl.Fc*tanh(4*(abs(v)/cyl.vs))+(cyl.Fs-cyl.Fc)*((abs(v)/cyl.vs)/.....
                ((1/4)*(abs(v)/cyl.vs)^2+3/4)^2))*sign(v)+cyl.sig2*v*tanh(4);
end

function F_mu = BengisuAkay(cyl,v)                      % Eqs. (15)-(16)
if abs(v) < cyl.vs
    F_mu = (-cyl.Fs/cyl.vs^2*(abs(v)-cyl.vs)^2+cyl.Fs)*sign(v);
else
    F_mu = (cyl.Fc+(cyl.Fs-cyl.Fc)*exp(-cyl.xi*(abs(v)-cyl.vs)))*sign(v)+cyl.sig2*v;
end
end


%% Dynamic models
function [F_mu,dz] = Dahl(cyl,v,delta)                  % Eqs. (17)-(18)
dz   = v-cyl.sig0/cyl.Fc*abs(v)*delta;
F_mu = cyl.sig0*delta+cyl.sig2*v;
end

function [F_mu,dz] = LuGre(cyl,v,q)                     % Eqs. (19)-(21)
g    = cyl.Fc+(cyl.Fs-cyl.Fc)*exp(-(abs(v)/cyl.vs)^cyl.n);
dz   = v-cyl.sig0*abs(v)/g*q;
F_mu = cyl.sig0*q+cyl.sig1*dz+cyl.sig2*v;
end

function [F_mu,dz] = MLuGre(cyl,v,z)                    % Eqs. (22)-(28)
q    = z(1);
h    = z(2);
g    = cyl.Fc+((1-abs(h))*cyl.Fs-cyl.Fc)*exp(-(abs(v)/cyl.vs)^cyl.n);
dq   = v-cyl.sig0*abs(v)/g*q;

Kf   = (1-cyl.Fc/cyl.Fs)*abs(cyl.vb)^(-2/3);
hss  = Kf*min(abs(v),abs(cyl.vb))^(2/3);
if v == 0
    tau_h = cyl.tau_h0;
elseif abs(h) <= hss
    tau_h = cyl.tau_hp;
else
    tau_h = cyl.tau_hn;
end
dh   = (hss-h)/tau_h;

dz   = [dq; dh];
F_mu = cyl.sig0*q+cyl.sig1*dq+cyl.sig2*v;
end


%% Hybrid model
function [F_mu,dw] = GMS(cyl,v,w)                       % Eqs. (29)-(36)
g    = cyl.Fc+(cyl.Fs-cyl.Fc)*exp(-(abs(v)/cyl.vs)^cyl.n);
phi  = g/cyl.Fs;
dw   = zeros(size(w));
for j = 1:numel(w)
    Fmax = cyl.nu_gms(j)*phi;
    if abs(cyl.k_gms(j)*w(j)) <= Fmax
        dw(j) = v;
    else
        wsat  = Fmax/cyl.k_gms(j);
        dw(j) = v-abs(v)/wsat*w(j);
    end
end
F_mu = sum(cyl.k_gms(:).*w(:)+cyl.eta_gms*dw(:))+cyl.alpha_gms*v;
end