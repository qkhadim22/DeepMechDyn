function [simData, modelNames, simTime] = ParameterVariation(modelFun, param, variations, options)
%PARAMETERVARIATION  Run a model for every combination of parameter values.
%
%   [simData, modelNames, simTime] = ParameterVariation(modelFun, param, variations, ...
%                                        useParallel=true, numWorkers=4)
%
%   modelFun    : function handle, result = modelFun(p), e.g.
%                 @(p) Simulate_Patu(Ts, expData, p, loadCase)
%   param       : base parameter struct
%   variations  : N-by-2 cell, one row per varied field of param: {field, values}, e.g.
%                 {"valveType",     param.valve_models;
%                  "bulkType",      param.BulkModulus;
%                  "cyl(1).alphaB", [0.01 0.38]}
%
%   Options (name=value):
%   useParallel : true runs the combinations in parfor (Parallel Computing Toolbox),
%                 false runs them one by one (default)
%   numWorkers  : number of CPU cores for parfor, 0 = MATLAB default pool size (default)
%
%   simData     : containers.Map, key = model name, value = result of modelFun
%   modelNames  : model names in run order, e.g. "PVG32_flow_assymetricDB_Wylie"
%   simTime     : time per run [s], the result's simTime field if modelFun returns one,
%                 otherwise the wall-clock time of the whole modelFun call

arguments
    modelFun                        function_handle
    param                           struct
    variations                      cell
    options.useParallel   (1,1)     logical = false
    options.numWorkers    (1,1)     double {mustBeInteger, mustBeNonnegative} = 0
end

fields   = string(variations(:, 1));
values   = variations(:, 2);
nVar     = numel(fields);
sizes    = cellfun(@numel, values)';
nRuns    = prod(sizes);

% Field paths -> setfield arguments, checked once before the runs
args     = cell(1, nVar);
leaf     = strings(1, nVar);
for k = 1:nVar
    [args{k}, leaf(k)] = path_to_args(fields(k));
    try
        getfield(param, args{k}{:});
    catch
        error("ParameterVariation: param.%s does not exist.", fields(k));
    end
end

fprintf('ParameterVariation: %d runs = %s\n', nRuns, ...
        strjoin(compose("%s (%d)", fields, sizes'), " x "));

results  = cell(1, nRuns);
names    = strings(1, nRuns);
simTime  = zeros(1, nRuns);

nWorkers = 0;                                   % 0 = normal loop on the client
if options.useParallel
    nWorkers = available_workers(min(options.numWorkers, nRuns));
end

parfor (r = 1:nRuns, nWorkers)
    idx      = cell(1, nVar);
    [idx{:}] = ind2sub([sizes 1], r);           % run number -> one index per variation
    p        = param;
    tag      = strings(1, nVar);
    for k = 1:nVar
        v      = get_value(values{k}, idx{k});
        p      = setfield(p, args{k}{:}, v);
        tag(k) = value_tag(leaf(k), v);
    end
    t0         = tic;
    res        = modelFun(p);
    simTime(r) = toc(t0);
    if isfield(res, 'simTime')
        simTime(r) = res.simTime;               % integration time reported by the model
    end
    results{r} = res;
    names(r)   = join(tag, "_");
    fprintf('%s: %.2f s\n', names(r), simTime(r));
end

simData    = containers.Map(cellstr(names), results);
modelNames = names;
end

%% Local functions
function [args, leaf] = path_to_args(path)
% "cyl(1).alphaB" -> {'cyl', {1}, 'alphaB'}, leaf = "alphaB"
parts = split(path, ".");
args  = {};
for i = 1:numel(parts)
    tok = regexp(parts(i), '^(\w+)(?:\(([\d,\s]+)\))?$', 'tokens', 'once');
    if isempty(tok), error("ParameterVariation: invalid field ""%s"".", path); end
    args{end+1} = char(tok(1));                                  %#ok<AGROW>
    if numel(tok) > 1 && strlength(tok(2)) > 0
        args{end+1} = num2cell(str2double(split(tok(2), ",")))'; %#ok<AGROW>
    end
end
leaf = string(args{end - iscell(args{end})});
end

function v = get_value(values, i)
if iscell(values), v = values{i}; else, v = values(i); end
end

function s = value_tag(leaf, v)
% text values name themselves, numbers get the field name: "Wylie", "alphaB0.38"
if isnumeric(v) || islogical(v), s = leaf + string(sprintf('%g', v)); else, s = string(v); end
end

function n = available_workers(numWorkers)
% Returns the number of parfor workers, 0 if parallel computing is not available.
n = 0;
if isempty(ver('parallel')), return; end        % no Parallel Computing Toolbox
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