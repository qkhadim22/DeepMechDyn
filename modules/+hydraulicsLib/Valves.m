function [Q_A,Q_B,u] = Valves(param,U,pA,pB)

% param: Hydraulic parameters
%     U: User control signal
% pA,pB: Piston-side and rod-side pressures
%   Q_A: Flow rate to piston side
%   Q_B: Flow rate from piston-rod side
%     u: Normalized spool signal (U for models without normalization)

switch param.valve_models
    case "PVG32_asymmetricDB"
        [Q_A,Q_B,u] = PVG32_asymmetricDB(param,U,pA,pB);
    case "PVG32_nominal"
        [Q_A,Q_B]   = PVG32_nominal(param,U,pA,pB);
        u           = U;
    case "PVG32_laminar"
        [Q_A,Q_B]   = PVG32_laminar(param,U,pA,pB);
        u           = U;
    case "DCV43"
        [Q_A,Q_B]   = DCV43(param,U,pA,pB);
        u           = U;
    otherwise
        error('Unknown valve model: %s', param.valve_models);
end
end


%% Proposed PVG32 model, asymmetric dead band
function [Q_A,Q_B,u] = PVG32_asymmetricDB(param,U,p_h1,p_h2)
u = (param.valve(1).U_N -U)/3;

if u > param.valve(1).u0
    Q_A = ((u -  param.valve(1).u0)/(1 -  param.valve(1).u0))*param.valve(1).Q0;
    Kv  = ((u -  param.valve(1).u0)/(1 -  param.valve(1).u0))*param.valve(1).Kv0;
    Q_B = Kv*sqrt(abs(p_h2-param.p_t))*sign(p_h2-param.p_t);
elseif u > -param.valve(1).u0
    Q_B = 1e-10;
    Q_A = 0;
else
    Q_B = -(abs(u) -  param.valve(1).u0)/(1 -  param.valve(1).u0)*param.valve(1).Q1;
    Kv  = (abs(u) -  param.valve(1).u0)/(1 -  param.valve(1).u0)*param.valve(1).Kv1;
    Q_A = -Kv*sqrt(abs(p_h1-param.p_t))*sign(p_h1-param.p_t);
end
end


%% Nominal PVG32 model, pressure compensated
function [Q_A,Q_B] = PVG32_nominal(param,U,p_h1,p_h2)
p_P     = param.p_P;
p_t     = param.p_t;
dp_C    = param.p_ref;

if U <= param.u_dl
    Q_B = param.Cv_BtoT*(param.u_dl-U)*sqrt(abs(p_h2-p_t))*sign(p_h2-p_t);
    if abs(p_P-p_h1) >= dp_C
        Q_A = param.Cv_PtoA*(param.u_dl-U)*sqrt(dp_C);
    else
        Q_A = param.Cv_PtoA*(param.u_dl-U)*sqrt(abs(p_P-p_h1))*sign(p_P-p_h1);
    end
elseif U >= param.u_dh
    Q_A = -param.Cv_AtoT*(U-param.u_dh)*sqrt(abs(p_h1-p_t))*sign(p_h1-p_t);
    if abs(p_P-p_h2) >= dp_C
        Q_B = -param.Cv_PtoB*(U-param.u_dh)*sqrt(dp_C);
    else
        Q_B = -param.Cv_PtoB*(U-param.u_dh)*sqrt(abs(p_P-p_h2))*sign(p_P-p_h2);
    end
else
    Q_A = 0;
    Q_B = 0;
end
end


%% PVG32 model with laminar-turbulent outlet
function [Q_A,Q_B] = PVG32_laminar(param,U,p_h1,p_h2)
u    = (param.valve(1).U_N -U)/3;
p_tr = 5e5;                                   % transition pressure [Pa]

if u > param.valve(1).u0
    Q_A = ((u -  param.valve(1).u0)/(1 -  param.valve(1).u0))*param.valve(1).Q0;
    Kv  = ((u -  param.valve(1).u0)/(1 -  param.valve(1).u0))*param.valve(1).Kv0;
    dp  = p_h2 - param.p_t;
    Cv  = Kv/sqrt(p_tr);
    if abs(dp) <= p_tr
        Q_B = Cv*dp;
    else
        Q_B = Kv*sqrt(abs(dp))*sign(dp);
    end
elseif u > -param.valve(1).u0
    Q_B = 1e-10;
    Q_A = 0;
else
    kv0 = (abs(u) -  param.valve(1).u0)/(1 -  param.valve(1).u0);
    Q_B = -kv0*param.valve(1).Q1;
    Kv  = kv0*param.valve(1).Kv1;
    dp  = p_h1 - param.p_t;
    Cv  = Kv/sqrt(p_tr);
    if abs(dp) <= p_tr
        Q_A = -Cv*dp;
    else
        Q_A = -Kv*sqrt(abs(dp))*sign(dp);
    end
end
end


%% 4/3 directional control valve
function [Q_A,Q_B] = DCV43(param,U,pA,pB)
p_P = param.p_P;
p_t = param.p_t;

if U >= 1e-6
    Q_A = param.CvA*(U)*sqrt(abs(p_P-pA))*sign(p_P-pA);
    Q_B = param.CvA*(U)*sqrt(abs(pB-p_t))*sign(pB-p_t);
elseif -1e-6 < U && U < 1e-6
    Q_A = 0;
    Q_B = 0;
else
    Q_A = param.CvA*(U)*sqrt(abs(pA-p_t))*sign(pA-p_t);
    Q_B = param.CvA*(U)*sqrt(abs(p_P-pB))*sign(p_P-pB);
end
end