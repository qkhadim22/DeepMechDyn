function [pA_dot,pB_dot,Be_h1,Be_h2,u] = dp_double_acting(t,param, s,ds,pA,pB,U,i)

l_A             = s - param.cyl(i).l_cyl;
l_B             = param.cyl(i).l_rod - l_A;
V_A             = param.VA+param.cyl(i).A_cyl*l_A;
V_B             = param.VB+param.cyl(i).A_rod*l_B;

[Be_h1,Be_h2]   = hydraulicsLib.EffectiveBulkModulus(param,pA,pB,i,l_A,l_B,V_A,V_B);
[Q_A,Q_B,u]     = hydraulicsLib.Valves(param,U,pA,pB);

% % Calculate the pressure derivatives
pA_dot          = (Be_h1/V_A)*(Q_A-param.cyl(i).A_cyl*ds);
pB_dot          = (Be_h2/V_B)*(param.cyl(i).A_rod*ds-Q_B);

end

