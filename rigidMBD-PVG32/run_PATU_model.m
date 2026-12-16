clear all
close all

%% Folders and file paths
addpath('./data/', '../modules/');

loadCase        = "180KG";                % "95KG", "180KG", "278KG"
mode            = "Identified";          % "Standard" or "Identified"
figDir          = './figures/';
expData         = importdata("data/Patu_loadCase_" + loadCase + ".mat");

%% Simulation time step (tEnd comes from the data)

Ts              = 1e-3;                    % must divide 1 ms, e.g. 1e-3, 5e-4, 2.5e-4
[param]         = Get_hydraulics_Patu(mode, loadCase);

%% Simulation case
runMode         = "single";                % "single" or "variation"
modelFun        = @(p) Simulate_Patu(Ts, expData, p, loadCase);

switch runMode
    case "single"
        param.valve_models  = "PVG32_asymmetricDB";
        param.cyl(1).bulk   = "Wylie";
%       param.cyl(1).alphaB = 38/100;

        modelName   = param.valve_models + "_" + param.cyl(1).bulk;
        simData            = containers.Map();
        simData(modelName) = modelFun(param);
        simTime     = simData(modelName).simTime;
        modelNames  = modelName;
        fprintf('%s: %.2f s\n', modelName, simTime);

    case "variation"
        variations = {"valve_models",   ["PVG32_asymmetricDB" "PVG32_nominal"];
                      "cyl(1).bulk",    ["Wylie" "Nykanen" "Ruan"];
%                     "cyl(1).alphaB",  [1 5 15 30 38 50]/100;
                     };

        [simData, modelNames, simTime] = ParameterVariation(modelFun, param, variations, ...
                                                            useParallel=true, numWorkers=4);
        modelName   = modelNames(end);
end
%% Plotting 
visualization.func_plot(simData, modelNames, expData, figDir, mode);

%% Animation (optional)
animate         = false;                   % true: animate the last run
dtAnim          = 50e-3;                   % time between frames [s], user defined
if animate
    [bodies,joints,pos,param_bod,actuators] = Get_multibody_Patu(loadCase);
    [~, z_dep0, z2_0] = InitialState(expData, bodies, joints, pos, actuators, param, param_bod);
    S       = simData(modelName);
    z       = S.states(1:2,:);
    z(2,:)  = z(2,:) - (deg2rad(expData(2,1)-expData(1,1)) - z2_0);   % back to the model reference
    visualization.Animate(S.Time, z, param_bod, joints, actuators, bodies, ...
                          struct('z_dep0', z_dep0, 'step', round(dtAnim/Ts), 'fps', round(1/dtAnim)));
end