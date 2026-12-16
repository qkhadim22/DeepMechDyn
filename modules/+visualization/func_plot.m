function [plots] = func_plot(simData, modelNames, expData, figDir, mode)

% Plots every variable in plots.names for all models, over the whole simulation.
% Axes: 4 equally spaced values. Time from 0 to tEnd; other axes = data range widened by 15 %.

% ---- global figure defaults ----
set(groot, 'defaultAxesTickLabelInterpreter','latex');
set(groot, 'defaultLegendInterpreter','latex');
nTicks = 4;
margin = 1.15;

% ---- colours and plot settings ----
[color,plots]   = visualization.Get_colors_plots();
colors          = [color.blue;color.green;color.purple; .....
    color.deeporange;color.brass;color.Golden ];
colors          = [colors; lines(max(0, numel(modelNames)-size(colors,1)))];   % more than 6 runs

nrmse  = @(sim, ex) 100*sqrt(mean((sim(:)-ex(:)).^2)) / (max(ex)-min(ex));   % NRMSE in %
plots.nrmse = zeros(numel(plots.names), numel(modelNames));                   % rows: plots.names, cols: modelNames

    for varIdx = 1:length(plots.names)

    figure('Units','centimeters','Position',[2 2 14 8],'Color','w');
    hold on
    legendHandles = [];
    legendLabels  = strings(0);
    allX          = [];                 % everything plotted, for the axis limits
    allY          = [];
    isTime        = true;               % false for the Fmu and Be plots (x is not time)

    for k = 1:numel(modelNames)
        S = simData(modelNames(k));
        t = S.Time;
        n = numel(t);
        E = [];                         % experimental line, if any

        switch plots.names(varIdx)
            case  'Fmu1'
                x_data = 1e-3*S.Hycyls(3,:);
                y_data = S.Hycyls(5,:);
                isTime = false;
            case  'Fmu2'
                x_data = 1e-3*S.Hycyls(4,:);
                y_data = S.Hycyls(6,:);
                isTime = false;
            case  'Be1'
                x_data = 1e-5*S.states(5,:);
                y_data = 1e-6*S.Hycyls(9,:);
                isTime = false;
            case  'Be2'
                x_data = 1e-5*S.states(6,:);
                y_data = 1e-6*S.Hycyls(10,:);
                isTime = false;
            case  {"z1", "dotz1"}
                x_data = t;
                y_data = rad2deg(S.states(varIdx,:));
                E      = expData(varIdx,1:n);
            case  {"z2", "dotz2"}
                x_data = t;
                y_data = rad2deg(S.states(varIdx-1,:)) + rad2deg(S.states(varIdx,:));
                E      = expData(varIdx,1:n);
            case  {"p1" "p2" "p3" "p4"}
                x_data = t;
                y_data = S.states(varIdx,:);
                E      = expData(varIdx,1:n);
            case  {"s1" "s2"}
                x_data = t;
                y_data = S.Hycyls(varIdx-8,:);
                E      = 1000*expData(varIdx,1:n);
            otherwise
                x_data = t;
                y_data = S.Hycyls(varIdx-8,:);
        end

        h = plot(x_data, y_data,'Color',colors(k,:),'LineWidth',2);
        legendHandles(end+1) = h;
        legendLabels(end+1)  = modelNames(k);
        allX = [allX, x_data];            %#ok<AGROW>
        allY = [allY, y_data];            %#ok<AGROW>

        % CSV export (not used yet)
        % T           = table(x_data(:), y_data(:), 'VariableNames', {'x','y'});
        % csvFileName = fullfile(figDir,plots.names(varIdx) + "_" + modelNames(k) + "_" + mode + ".csv");
        % writetable(T, csvFileName, 'Delimiter',',');

        if ~isempty(E)
            plots.nrmse(varIdx,k) = nrmse(y_data, E);
        end
        if ~isempty(E) && k == numel(modelNames)            % experimental line once, on top
            hExp = plot(x_data, E,'Color','k','LineWidth',2);
            legendHandles(end+1) = hExp;
            legendLabels(end+1)  = "Experimental";
            allY = [allY, E];             %#ok<AGROW>
        end
    end

    % ---- axis limits and ticks ----
    if isTime
        [xLim, xTk] = timeAxis(max(allX), nTicks);
    else
        [xLim, xTk] = boxAxis(allX, nTicks, margin);
    end
    [yLim, yTk] = boxAxis(allY, nTicks, margin);

    xlabel(plots.xlabels(varIdx),'Interpreter','latex');
    ylabel(plots.ylabels(varIdx),'Interpreter','latex');
    xlim(xLim);   xticks(xTk);
    ylim(yLim);   yticks(yTk);
    grid on;
    box on;
    set(gca,'FontSize',12,'LineWidth',2);
    legend(legendHandles, legendLabels,'Interpreter','none', ...
        'FontName','Times New Roman', ...
        'FontSize',6, ...
        'Location','northeast');
    exportgraphics(gcf, fullfile(figDir, plots.names(varIdx) + "_" + mode + ".pdf"), ...
        'ContentType','vector', 'BackgroundColor','none');

    end

% ---- NRMSE table: rows = signals with measurements, columns = models ----
hasExp      = any(plots.nrmse ~= 0, 2);
plots.Tnrmse = array2table(plots.nrmse(hasExp,:), 'RowNames', cellstr(plots.names(hasExp)), ...
                           'VariableNames', cellstr(modelNames));
disp(plots.Tnrmse)
% writetable(plots.Tnrmse, fullfile(figDir, "NRMSE_" + mode + ".csv"), 'WriteRowNames', true);
end


%% Time axis: [0, xMax/3, 2*xMax/3, xMax], rounded
function [lim, ticks] = timeAxis(tEnd, nTicks)
lim   = [0 tEnd];
ticks = unique(round(linspace(0, tEnd, nTicks)));
end


%% Other axes: data range widened by 15 % around its middle, nTicks equal steps
function [lim, ticks] = boxAxis(v, nTicks, margin)
v    = v(isfinite(v));
lo   = min(v);   hi = max(v);
if hi == lo, lo = lo - 1; hi = hi + 1; end       % constant signal
mid  = (lo + hi)/2;
half = margin*(hi - lo)/2;
d    = 10^(floor(log10(2*half)) - 1);            % rounding unit: 2 significant digits of the range
step = d*ceil(2*half/((nTicks-1)*d));            % equal steps, multiple of d
lo   = d*floor((mid - half)/d);
lim  = [lo, lo + (nTicks-1)*step];
ticks = lim(1):step:lim(2);
end
