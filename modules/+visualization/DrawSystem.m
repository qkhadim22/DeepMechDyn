function h = DrawSystem(z, param_bod, joints, actuators, bodies, h)

% General drawing of a planar multibody system at the relative coordinates z
%
%   h = DrawSystem(z, param_bod, joints, actuators, bodies)      create the drawing
%   h = DrawSystem(z, param_bod, joints, actuators, bodies, h)   update an existing drawing
%
% Each body is drawn once in its own frame (center of mass) inside an hgtransform,
% so a new pose only updates the transformation matrices and the actuator lines.
%
% Inputs
%   z          : relative joint coordinates (nz x 1)
%   param_bod  : parent, ubar_joint, ubar_cm (see RecursiveKinematics)
%   joints     : cut joints, ibody, jbody, bar_ibody, bar_jbody      ([] if none)
%   actuators  : ibody, ubar_i, jbody, ubar_j  (body 0 = ground)     ([] if none)
%   bodies     : optional fields per body
%                  name      text label
%                  graphics  struct with Faces, Vertices (2 or 3 columns, body frame),
%                            or a file name of an STL in the body frame
%
% Output
%   h          : handles (axes, body transforms, actuator lines)

Bodies = multibodyLib.RecursiveKinematics(z,[],[],param_bod);
nb     = numel(param_bod.parent);
na     = numel(actuators);

if nargin < 6 || isempty(h)
    h = createDrawing(param_bod, joints, actuators, bodies, nb, na);
end

% Bodies: rotation and translation of each body frame
for i = 1:nb
    h.body(i).Matrix = makehgtform('translate',[Bodies.R(:,i); 0],'zrotate',Bodies.phi(i));
end

% Actuators: lines between their two points
for k = 1:na
    ri = globalPoint(Bodies, actuators(k).ibody, actuators(k).ubar_i);
    rj = globalPoint(Bodies, actuators(k).jbody, actuators(k).ubar_j);
    set(h.act(k), 'XData', [ri(1) rj(1)], 'YData', [ri(2) rj(2)]);
end
drawnow limitrate
end


%% Create the drawing once, every body in its own frame
function h = createDrawing(param_bod, joints, actuators, bodies, nb, na)
h.ax = gca;
hold(h.ax,'on'); axis(h.ax,'equal'); grid(h.ax,'on');
col  = lines(nb);

for i = 1:nb
    h.body(i) = hgtransform('Parent',h.ax);
    P = bodyPoints(i, param_bod, joints, actuators);    % points of body i, body frame

    if isfield(bodies,'graphics') && ~isempty(bodies(i).graphics)
        drawGraphics(bodies(i).graphics, h.body(i), col(i,:));
    else
        for c = 2:size(P,2)                              % lines from own joint to every point
            plot(h.body(i), P(1,[1 c]), P(2,[1 c]), '-', 'Color', col(i,:), 'LineWidth', 3);
        end
        plot(h.body(i), P(1,:), P(2,:), 'o', 'Color', col(i,:), 'MarkerFaceColor', 'w');
    end
    plot(h.body(i), 0, 0, '+', 'Color', col(i,:), 'MarkerSize', 8);   % center of mass

    if isfield(bodies,'name')
        text(h.body(i), 0, 0, ['  ' char(bodies(i).name)], 'Color', col(i,:));
    end
end

% Cut joints: one marker on each side, they coincide when the loop is closed
for k = 1:numel(joints)
    if joints(k).ibody > 0
        u = joints(k).bar_ibody;
        plot(h.body(joints(k).ibody), u(1), u(2), 'mo', 'MarkerFaceColor', 'm');
    end
    if joints(k).jbody > 0
        u = joints(k).bar_jbody;
        plot(h.body(joints(k).jbody), u(1), u(2), 'bo', 'MarkerSize', 9);
    end
end

% Actuators: drawn in global coordinates, updated for every pose
h.act = gobjects(na,1);
for k = 1:na
    h.act(k) = plot(h.ax, [0 0], [0 0], 'k-o', 'LineWidth', 2, 'MarkerFaceColor', 'k');
end
end


%% All points of body i in its own frame (from the center of mass)
%   own joint, center of mass, joints of its children, cut-joint points, actuator points
function P = bodyPoints(i, param_bod, joints, actuators)
P = [-param_bod.ubar_cm(:,i), [0;0]];                              % own joint, center of mass
for c = find(param_bod.parent == i)
    P(:,end+1) = param_bod.ubar_joint(:,c) - param_bod.ubar_cm(:,i);  % child joints
end
for k = 1:numel(joints)
    if joints(k).ibody == i, P(:,end+1) = joints(k).bar_ibody; end
    if joints(k).jbody == i, P(:,end+1) = joints(k).bar_jbody; end
end
for k = 1:numel(actuators)
    if actuators(k).ibody == i, P(:,end+1) = actuators(k).ubar_i; end
    if actuators(k).jbody == i, P(:,end+1) = actuators(k).ubar_j; end
end
end


%% Graphics in the body frame: STL file or Faces/Vertices
function drawGraphics(g, parent, col)
if ischar(g) || isstring(g)
    tr = stlread(g);
    g  = struct('Faces', tr.ConnectivityList, 'Vertices', tr.Points);
end
patch(parent, 'Faces', g.Faces, 'Vertices', g.Vertices, ...
      'FaceColor', col, 'EdgeColor', 'none', 'FaceAlpha', 0.6);
end


%% Global position of a point given from the center of mass (body 0 = ground)
function r = globalPoint(Bodies, b, ubar)
if b == 0
    r = ubar;
else
    c = cos(Bodies.phi(b));  s = sin(Bodies.phi(b));
    r = Bodies.R(:,b) + [c*ubar(1) - s*ubar(2); s*ubar(1) + c*ubar(2)];
end
end
