function R = RotationUtils(type,in)

% type : "planar" -> 2x2 rotation, in = angle
%        "x","y","z" -> 3x3 elementary rotation, in = angle
%        "xyz"  -> 3x3 rotation Rx*Ry*Rz, in = [theta psi phi]
%        "skew" -> 3x3 skew-symmetric matrix, in = 3x1 vector
%        "perp" -> 2x1 perpendicular vector I_til*v, in = 2x1 vector

switch type
    case "planar"
        R = planar(in);
    case "x"
        R = rotX(in);
    case "y"
        R = rotY(in);
    case "z"
        R = rotZ(in);
    case "xyz"
        R = rotX(in(1))*rotY(in(2))*rotZ(in(3));
    case "skew"
        R = skew(in);
    case "perp"
        R = [-in(2); in(1)];
    otherwise
        error('Unknown rotation type: %s', type);
end
end


function R = planar(theta)
R = [cos(theta) -sin(theta);
    sin(theta)  cos(theta)];
end

function R = rotX(theta)
R = [1  0           0;
    0  cos(theta) -sin(theta);
    0  sin(theta)  cos(theta)];
end

function R = rotY(theta)
R = [ cos(theta)  0  sin(theta);
    0           1  0;
    -sin(theta)  0  cos(theta)];
end

function R = rotZ(theta)
R = [cos(theta) -sin(theta)  0;
    sin(theta)  cos(theta)  0;
    0           0           1];
end

function S = skew(v)
S = [ 0     -v(3)   v(2);
    v(3)   0     -v(1);
    -v(2)   v(1)   0   ];
end