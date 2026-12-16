function Zf = Animate(t, z, param_bod, joints, actuators, bodies, opts)

% Animation of a planar multibody system from a simulation
%
%   Zf = Animate(t, z, param_bod, joints, actuators, bodies)
%   Zf = Animate(t, z, param_bod, joints, actuators, bodies, opts)
%
% Inputs
%   t          : time (1 x N)
%   z          : coordinates (nz x N), or only the independent coordinates
%                (n_ind x N); the dependent ones are then found with
%                ClosedLoop("CoordinatesSolve") from opts.z_dep0
%   param_bod, joints, actuators, bodies : see DrawSystem
%   opts       : optional fields
%                  z_dep0   initial guess of the dependent coordinates (needed for n_ind x N)
%                  step     draw every step-th sample      (default 1)
%                  video    file name of an MPEG-4 video    (default "", no video)
%                  fps      frames per second of the video  (default 30)
%
% Output
%   Zf         : full coordinates of the drawn frames (nz x number of frames)

if nargin < 7, opts = struct(); end
step  = getOpt(opts, 'step',  1);
video = getOpt(opts, 'video', "");
fps   = getOpt(opts, 'fps',   30);

idx   = 1:step:size(z,2);
nf    = numel(idx);
nInd  = numel(param_bod.Index_ind);

%% Full coordinates of every frame
if size(z,1) == nInd
    Zf    = zeros(param_bod.nz, nf);
    z_dep = opts.z_dep0;
    for k = 1:nf
        Coords  = multibodyLib.ClosedLoop("CoordinatesSolve", z(:,idx(k)), zeros(nInd,1), z_dep, joints, param_bod);
        Zf(:,k) = Coords.z;
        z_dep   = Coords.z(param_bod.Index_dep);       % warm start for the next frame
    end
else
    Zf = z(:,idx);
end

%% Fixed axis limits from all joints, centers of mass and ground points
P = zeros(2,0);
for k = 1:nf
    B = multibodyLib.RecursiveKinematics(Zf(:,k), [], [], param_bod);
    P = [P, B.rj, B.R];                                  %#ok<AGROW>
end
for k = 1:numel(actuators)
    if actuators(k).ibody == 0, P(:,end+1) = actuators(k).ubar_i; end
    if actuators(k).jbody == 0, P(:,end+1) = actuators(k).ubar_j; end
end
pmin = min(P,[],2);  pmax = max(P,[],2);
m    = 0.1*max(pmax - pmin);

%% Animation
h = visualization.DrawSystem(Zf(:,1), param_bod, joints, actuators, bodies);
xlim(h.ax, [pmin(1)-m, pmax(1)+m]);
ylim(h.ax, [pmin(2)-m, pmax(2)+m]);

if strlength(video) > 0
    v = VideoWriter(video, 'MPEG-4');
    v.FrameRate = fps;
    open(v);
end

for k = 1:nf
    visualization.DrawSystem(Zf(:,k), param_bod, joints, actuators, bodies, h);
    title(h.ax, sprintf('t = %.3f s', t(idx(k))));
    if strlength(video) > 0
        writeVideo(v, getframe(h.ax.Parent));
    end
end

if strlength(video) > 0
    close(v);
end
end


%% Option with default value
function val = getOpt(opts, name, default)
if isfield(opts, name) && ~isempty(opts.(name))
    val = opts.(name);
else
    val = default;
end
end
