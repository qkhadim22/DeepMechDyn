function [Be_h1,Be_h2] = EffectiveBulkModulus(param,pA,pB,i,l_A,l_B,V_A,V_B)

% param: Hydraulic parameters
% pA,pB: Piston-side and rod-side pressures
%     i: Cylinder index
%  l_A,l_B: Chamber lengths
%  V_A,V_B: Chamber volumes
% Be_h1,Be_h2: Effective bulk moduli of piston-side and rod-side chambers

switch param.cyl(i).bulk
    case "Nominal"
        [Be_h1,Be_h2] = Nominal(param,i,l_A,l_B,V_A,V_B);
    case "Nykanen"
        [Be_h1,Be_h2] = Nykanen(param,pA,pB,i);
    case "Ruan"
        [Be_h1,Be_h2] = Ruan(param,pA,pB,i);
    case "Wylie"
        [Be_h1,Be_h2] = Wylie(param,pA,pB,i);
    case "Pressures"
        [Be_h1,Be_h2] = Pressures(param,pA,pB);
    otherwise
        error('Unknown bulk modulus model: %s', param.cyl(i).bulk);
end
end


function [Be_h1,Be_h2] = Nominal(param,i,l_A,l_B,V_A,V_B)
Vh1     = param.VA;
Vh2     = param.VB;
Bh      = param.Beh;
Bc      = param.Bec;
Bo      = param.BeO;

Be_h1 = 1/((1/Bo)+(param.cyl(i).A_cyl*l_A/(V_A*Bc))+(Vh1/(V_A*Bh)));
Be_h2 = 1/((1/Bo)+(param.cyl(i).A_rod*l_B/(V_B*Bc))+(Vh2/(V_B*Bh)));
end


function [Be_h1,Be_h2] = Pressures(param,pA,pB)
uBeta = pA/param.pBetaA;
if uBeta > 1
    Be_h1 = param.betaMaxA;
else
    Be_h1 = (3*uBeta^2 - 2*uBeta^3)*param.betaMaxA;
end

uBeta = pB/param.pBetaB;
if uBeta > 1
    Be_h2 = param.betaMaxB;
else
    Be_h2 = (3*uBeta^2 - 2*uBeta^3)*param.betaMaxB;
end
end


function [Be_h1,Be_h2] = Wylie(param,pA,pB,i)
P0       = 1e5;
lambdaA  = 1.4;
lambdaB  = 1.4;
alphaA   = param.cyl(i).alphaA;
alphaB   = param.cyl(i).alphaB;
cA       = alphaA * (P0 / pA)^(1/lambdaA)* (param.BeO/ (lambdaA* pA) - 1);
cB       = alphaB * (P0 / pB)^(1/lambdaB)* (param.BeO/ (lambdaB* pB) - 1);

Be_h1 = param.BeO ./ (1 + cA);
Be_h2 = param.BeO ./ (1 + cB);
end


function [Be_h1,Be_h2] = Nykanen(param,pA,pB,i)
P0B      = 1e5;
P0A      = P0B;
lambda   = 1.4;
alphaA   = param.cyl(i).alphaA;
alphaB   = param.cyl(i).alphaB;

cA     = alphaA .* (P0A ./ pA).^(1./lambda);
dA     = (1 - alphaA) ./ (1 + (pA - P0A)./param.BeO);
cB     = alphaB .* (P0B ./ pB).^(1./lambda);
dB     = (1 - alphaB) ./ (1 + (pB - P0B)./param.BeO);

Be_h1 = (cA + dA) ./ ( cA./(lambda .* pA) + ...
                (1 - alphaA) ./ ( (1 + (pA - P0A)./param.BeO).^2 .* param.BeO ) );
Be_h2 = (cB + dB) ./ ( cB./(lambda .* pB) + ...
                (1 - alphaB) ./ ( (1 + (pB - P0B)./param.BeO).^2 .* param.BeO ) );
end


function [Be_h1,Be_h2] = Ruan(param,pA,pB,i)
P0       = 1e5;
alphaA   = param.cyl(i).alphaA;
alphaB   = param.cyl(i).alphaB;
pcA      = param.pCA;
pcB      = param.pCB;

if (pA > P0) && (pA < pcA)
    Be_h1 = param.BeO ./ ( alphaA * P0 * param.BeO * (1./pA^2 - 1./pcA^2) + 1 );
else
    Be_h1 = param.BeO;
end
Be_h2 = param.BeO ./ ( alphaB * P0 * param.BeO * (1./pB^2 - 1./pcB^2) + 1 );
end