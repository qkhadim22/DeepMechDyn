function [simData, modelNames, simTime] = ParameterVariation(modelFun, param, options)
%PARAMETERVARIATION  Run a model for every combination of parameter values.
%
%   [simData, modelNames, simTime] = ParameterVariation(modelFun, param, ...
%                                        useParallel=true, numWorkers=4)
%
%   modelFun    : function handle, result = modelFun(p), e.g.
%                 @(p) Simulate_Patu(Ts, expData, p, loadCase)
%   param       : parameter struct. Every field (also inside struct arrays such as
%                 param.cyl(1)) that holds more than one value is varied, e.g.
%                   param.valve_models  = ["PVG32_asymmetricDB" "PVG32_nominal"];
%                   param.cyl(1).bulk   = ["Wylie" "Nykanen" "Ruan"];
%                   param.cyl(1).alphaB = [0.01 0.38];
%                 More than one value: string arrays, and numeric or logical vectors.
%                 Text in char ('double_acting') and cell values count as one value.
%                 No such field: one run, named "base".
%
%   Options (name=value):
%   useParallel : true runs the combinations in parfor (Parallel Computing Toolbox),
%                 false runs them one by one (default)
%   numWorkers  : number of CPU cores for parfor, 0 = MATLAB default pool size (default)
%
%   simData     : containers.Map, key = model name, value = result of modelFun
%   modelNames  : model names in run order, e.g. "PVG32_asymmetricDB_Wylie"
%   simTime     : time per run [s], the result's simTime field if modelFun returns one,
%                 otherwise the wall-clock time of the whole modelFun call

arguments
    modelFun                        function_handle
    param                           struct
    options.useParallel   (1,1)     logical = false
    options.numWorkers    (1,1)     double {mustBeInteger, mustBeNonnegative} = 0
end

[args, fields, values] = find_variations(param, {}, "");
nVar     = numel(fields);
sizes    = cellfun(@numel, values);
nRuns    = prod(sizes);                         % 1 when nothing is varied

if nVar > 0
    fprintf('ParameterVariation: %d runs = %s\n', nRuns, ...
            strjoin(compose("%s (%d)", fields', sizes'), " x "));
end

results  = cell(1, nRuns);
names    = strings(1, nRuns);
simTime  = zeros(1, nRuns);

nWorkers = 0;                                   % 0 = normal loop on the client
if options.useParallel && nRuns > 1             % no pool for a single run
    nWorkers = available_workers(min(options.numWorkers, nRuns));
end

parfor (r = 1:nRuns, nWorkers)
    idx      = cell(1, max(nVar,1));
    [idx{:}] = ind2sub([sizes 1 1], r);         % run number -> one index per variation
    p        = param;
    tag      = strings(1, nVar);
    for k = 1:nVar
        v      = get_value(values{k}, idx{k});
        p      = setfield(p, args{k}{:}, v);
        tag(k) = value_tag(args{k}{end}, v);
    end
    t0         = tic;
    res        = modelFun(p);
    simTime(r) = toc(t0);
    if isfield(res, 'simTime')
        simTime(r) = res.simTime;               % integration time reported by the model
    end
    results{r} = res;
    if nVar == 0, names(r) = "base"; else, names(r) = join(tag, "_"); end
    fprintf('%s: %.2f s\n', names(r), simTime(r));
end

simData    = containers.Map(cellstr(names), results);
modelNames = names;
end

%% Local functions
function [args, fields, values] = find_variations(s, args0, name0)
% Fields with more than one value: setfield arguments, names and values
args = {};  fields = strings(0);  values = {};
for f = string(fieldnames(s))'
    v = s.(f);
    if isstruct(v)                              % e.g. param.cyl(1), param.cyl(2)
        for i = 1:numel(v)
            [a, n, x] = find_variations(v(i), [args0, {char(f), {i}}], name0 + f + "(" + i + ").");
            args = [args, a];  fields = [fields, n];  values = [values, x];   %#ok<AGROW>
        end
    elseif (isstring(v) || isnumeric(v) || islogical(v)) && numel(v) > 1
        args{end+1}   = [args0, {char(f)}];     %#ok<AGROW>  e.g. {'cyl', {1}, 'bulk'}
        fields(end+1) = name0 + f;              %#ok<AGROW>  e.g. "cyl(1).bulk"
        values{end+1} = v;                      %#ok<AGROW>
    end
end
end

function v = get_value(values, i)
if iscell(values), v = values{i}; else, v = values(i); end
end

function s = value_tag(leaf, v)
% text values name themselves, numbers get the field name: "Wylie", "alphaB0.38"
if isnumeric(v) || islogical(v), s = string(leaf) + string(sprintf('%g', v)); else, s = string(v); end
end

function n = available_workers(numWorkers)
% Returns the number of parfor workers, 0 if parallel computing is not available.
n = 0;
if isempty(ver('parallel'))                     % no Parallel Computing Toolbox
    warning("ParameterVariation: Parallel Computing Toolbox not installed, runs one by one.");
    return;
end
pool = gcp('nocreate');
if numWorkers > 0 && ~isempty(pool) && pool.NumWorkers ~= numWorkers
    delete(pool);                               % restart the pool with the requested size
    pool = [];
end
if isempty(pool)
    if numWorkers > 0
        pool = parpool(numWorkers);
    else
        pool = parpool;                         % MATLAB default pool size
    end
end
n = pool.NumWorkers;
end
