function [Fh, F_mu] = HydraulicForce(param,pA,pB, s, dots,i)

l_A         = s - param.cyl(i).l_cyl;
l_B         = param.cyl(i).l_rod - l_A;

% Pressure force
switch param.cyl(i).type
    case "double_acting"
        Fp = double_acting(param,pA,pB,i);
    otherwise
        error('Unknown cylinder type: %s', param.cyl(i).type);
end

% End-damper force
if l_A <= param.cyl(i).ld
    Fd = param.cyl(i).k*(param.cyl(i).ld - l_A) - param.cyl(i).c*dots;
elseif l_B <= param.cyl(i).ld
    Fd = -param.cyl(i).k*(param.cyl(i).ld - l_B) - param.cyl(i).c*dots;
else
    Fd = 0;
end

% Friction force (pressure-dependent part inactive when Kp = 0)
param.cyl(i).Fc = param.cyl(i).Fc*(1 + param.cyl(i).Kp*Fp);
param.cyl(i).Fs = param.cyl(i).Fs*(1 + param.cyl(i).Kp*Fp);
F_mu            = hydraulicsLib.Friction(param,dots,i);


% Net hydraulic force
Fh          = Fp-F_mu+Fd;
end


function Fp = double_acting(param,pA,pB,i)
Fp          = pA*param.cyl(i).A_cyl-pB*param.cyl(i).A_rod;
end