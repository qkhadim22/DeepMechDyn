function [param] = Get_hydraulics_Patu(BeCase, loadCase)
% Hydraulic parameters of the PATU crane.
% BeCase:   "Standard" or "Identified" (Table II), effective bulk modulus
% loadCase: "95KG", "180KG" or "278KG", friction and valve neutral voltage
if nargin < 1
    BeCase   = "Standard";
end
if nargin < 2
    loadCase = "180KG";
end

%% Models (read by +hydraulicsLib)
param.valve_models      = "PVG32_asymmetricDB";
param.integrator.solver = "RK4";          % "RK4", "ode45", "ode23", "ode78", "ode89", "ode113",% "ode15s", "ode23s", "ode23t", "ode23tb"
param.integrator.RelTol  = 1e-3;           % MATLAB solvers only
param.integrator.AbsTol  = 1e-6;
param.cyl(1).type       = 'double_acting';
param.cyl(2).type       = 'double_acting';
param.cyl(1).friction   = "BrownMcPhee";
param.cyl(2).friction   = "BrownMcPhee";
param.cyl(1).bulk       = "Wylie";                  % "Nominal", "Nykanen", "Ruan", "Wylie", "Pressures"
param.cyl(2).bulk       = "Nominal";

%% Fluid and lines
param.BeO           =  1600e6;                      % Oil bulk modulus          (Table II: beta_o)
param.Beh           =  700e6;                       %                           (Table II: beta_h)
param.Bec           =  2.1e11;                      %                           (Table II: beta_c)
param.VA            =  pi/4*(12.7e-3)^2*1.5;        % Volume of line between valve and piston side
param.VB            =  pi/4*(12.7e-3)^2*1.5;        % Volume of line between valve and piston-rod side
param.p_P           =  92e5;                        % Pump pressure
param.p_t           =  1e5;                         % Tank pressure
param.tau           =  30e-3;                       % Valve input filter time constant

%% PVG32 valves (asymmetric dead band model)
param.valve(1).u0   = 0.8/7;
param.valve(1).p_ref= 7e5;
param.valve(1).Q0   = 35/6e4;
param.valve(1).Q1   = 40/6e4;
param.valve(1).Kv0  = param.valve(1).Q0 / sqrt(param.valve(1).p_ref);
param.valve(1).Kv1  = param.valve(1).Q1 / sqrt(param.valve(1).p_ref);

param.valve(2).u0   = 0.8/7;
param.valve(2).p_ref= 7e5;
param.valve(2).Q0   = 40/6e4;
param.valve(2).Kv0  = param.valve(2).Q0 / sqrt(param.valve(2).p_ref);

%% PVG32 valves (nominal and laminar models)
param.u_dl          = 5.20;                         % 5.4
param.u_dh          = 6.2;                          % 6.6
param.p_ref         = 20e5;
V_nom               = 7.5;
Q_nomA              = 62/60000;                     % l/min
Q_nomB              = 50/60000;                     % l/min
Q_A                 = 95/60000;   p_A = 53.5e5;
Q_B                 = 145/60000;  p_B = 35e5;

param.Cv_PtoA       = Q_nomA / ((4.4 - 2.5)  * sqrt(param.p_ref));
param.Cv_PtoB       = Q_nomB / ((V_nom- 5.6) * sqrt(param.p_ref));
param.Cv_BtoT       = Q_B    / ((4.4 - 2.5)  * sqrt(p_B));
param.Cv_AtoT       = Q_A    / ((V_nom- 5.6) * sqrt(p_A));
param.CvA           = Q_nomA / (12.6 * sqrt(param.p_ref));
% Table I values (40, 135 L/min/sqrt(bar), Delta p_C = 7 bar, normalized spool) were tested
% on 2026-12-03: the simulation diverged (singular constraint matrix), so not used.

%% Cylinder 1 (bore 100, rod 56, stroke 535)
param.cyl(1).A_cyl  = (pi/4)*(100e-3)^2;
param.cyl(1).A_rod  = param.cyl(1).A_cyl-(pi/4)*(56e-3)^2;
param.cyl(1).l_rod  = 535e-3;                       % Rod length, stroke 535
param.cyl(1).l_cyl  = 820e-3;                       % Cylinder length, min length: drawing 793–800, data fits 820
param.cyl(1).ld     = 40e-3;                        % End-stop length
param.cyl(1).k      = 1e5;                          % End-stop stiffness
param.cyl(1).c      = 5e4;                          % End-stop damping
param.cyl(1).Kp     = 0;                            % Pressure dependence of friction

%% Cylinder 2
param.cyl(2).A_cyl  = (pi/4)*(100e-3)^2;
param.cyl(2).A_rod  = param.cyl(2).A_cyl-(pi/4)*(56e-3)^2;
param.cyl(2).l_rod  = 780e-3;                       % Rod length
param.cyl(2).l_cyl  = 1050e-3;                      % Cylinder length
param.cyl(2).ld     = 200e-3;
param.cyl(2).k      = 10e6;
param.cyl(2).c      = 5e3;
param.cyl(2).Kp     = 0;
param.cyl(2).alphaA = 2e-7;
param.cyl(2).alphaB = 2e-8;

%% Effective bulk modulus of cylinder 1 (Table II)
% p_a = 1 bar and k = 1.4 are set inside Wylie, Nykanen and Ruan (P0, lambda)
switch BeCase
    case "Standard"
        param.betaMaxA      = 1000e6;   % beta_eh1,max
        param.betaMaxB      = 1000e6;   % beta_eh2,max
        param.pBetaA        = 30e5;     % p_beta_eh1
        param.pBetaB        = 30e5;     % p_beta_eh2
        param.cyl(1).alphaA = 1/100;    % alpha_h1
        param.cyl(1).alphaB = 1/100;    % alpha_h2
        param.pCA           = 80e5;     % p_Ch1
        param.pCB           = 80e5;     % p_Ch2
    case "Identified"
        param.betaMaxA      = 1600e6;
        param.betaMaxB      = 300e6;
        param.pBetaA        = 80e5;
        param.pBetaB        = 50e5;
        param.cyl(1).alphaA = 1/100;
        param.cyl(1).alphaB = 38/100;
        param.pCA           = 80e5;
        param.pCB           = 50e5;
    otherwise
        error('Unknown BeCase: use "Standard" or "Identified"');
end

%% Friction (Brown-McPhee) and valve neutral voltage, load specific
switch loadCase
    case "180KG"                                    % tuned
        param.cyl(1).Fc = 3.5*1260;  param.cyl(1).Fs = 3.5*1400;  param.cyl(1).sig2 = 3.5*1000;  param.cyl(1).vs = 5e-3;
        param.cyl(2).Fc = 210*3;     param.cyl(2).Fs = 350*3;     param.cyl(2).sig2 = 330*3;     param.cyl(2).vs = 5.0e-4;
        param.valve(1).U_N = 5.8;    param.valve(2).U_N = 5.80;
    case "95KG"                                     % to be tuned
        param.cyl(1).Fc = 10;        param.cyl(1).Fs = 15;        param.cyl(1).sig2 = 20;        param.cyl(1).vs = 2e-3;
        param.cyl(2).Fc = 210*3;     param.cyl(2).Fs = 350*3;     param.cyl(2).sig2 = 330*3;     param.cyl(2).vs = 5.0e-4;
        param.valve(1).U_N = 5.745;  param.valve(2).U_N = 5.8;
    case "278KG"                                    % to be tuned
        param.cyl(1).Fc = 1260;      param.cyl(1).Fs = 1400;      param.cyl(1).sig2 = 1000;      param.cyl(1).vs = 2e-3;
        param.cyl(2).Fc = 210;       param.cyl(2).Fs = 350;       param.cyl(2).sig2 = 330;       param.cyl(2).vs = 5.0e-4;
        param.valve(1).U_N = 5.8;    param.valve(2).U_N = 5.80;
    otherwise
        error('Unknown loadCase: use "95KG", "180KG" or "278KG"');
end
end
