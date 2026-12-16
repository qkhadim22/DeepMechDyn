function [state,Z] = Rk4(fun,dt,tNow,y0)

% One step of the classical 4th-order Runge-Kutta method
%   fun   : [dy,Z] = fun(t,y), Z = optional outputs (e.g. forces, pressures)
%   dt    : time step
%   tNow  : current time
%   y0    : current state
%   state : state at tNow+dt
%   Z     : outputs of fun at the last stage

h2 = 0.5*dt;

k1 = fun(tNow,    y0);
k2 = fun(tNow+h2, y0 + h2*k1);
k3 = fun(tNow+h2, y0 + h2*k2);
if nargout > 1
    [k4,Z] = fun(tNow+dt, y0 + dt*k3);
    Z      = Z(:);
else
    k4     = fun(tNow+dt, y0 + dt*k3);
end

state = y0 + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
state = state(:);
end
