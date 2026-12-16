function y = Integrate(fun, tspan, y0, settings)
% Integrates dy = fun(t,y) and returns the states at the times tspan.
%
%   fun      : function handle, dy = fun(t,y)
%   tspan    : output times (1 x N)
%   y0       : initial state (n x 1)
%   settings : solver  "RK4" (fixed step = tspan spacing, default), or a MATLAB solver:
%                      "ode45", "ode23", "ode78", "ode89", "ode113",
%                      "ode15s", "ode23s", "ode23t", "ode23tb"
%              RelTol, AbsTol, MaxStep  MATLAB solvers only (defaults 1e-3, 1e-6, none)
%   y        : states at tspan (n x N)

solver = getOpt(settings, 'solver', "RK4");
switch solver
    case "RK4"
        y = zeros(numel(y0), numel(tspan));  y(:,1) = y0;
        for k = 2:numel(tspan)
            y(:,k) = integratorsLib.Rk4(fun, tspan(k)-tspan(k-1), tspan(k-1), y(:,k-1));
        end
    otherwise
        opts   = odeset('RelTol',  getOpt(settings, 'RelTol',  1e-3), ...
                        'AbsTol',  getOpt(settings, 'AbsTol',  1e-6), ...
                        'MaxStep', getOpt(settings, 'MaxStep', tspan(end)-tspan(1)));
        odeFun = str2func(solver);
        [~, Y] = odeFun(fun, tspan, y0, opts);       % results exactly at tspan
        y      = Y.';
end
end

function val = getOpt(s, name, default)
if isfield(s, name), val = s.(name); else, val = default; end
end
