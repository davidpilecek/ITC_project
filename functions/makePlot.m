
function [fig, ax] = makePlot(x, y, labels, filename, opts)
% makePlot - Publication-ready plots for the ITC project.
%
% Example:
% makePlot(t, [reference, measured], ...
%     ["Reference", "Measured"], "altitude_tracking", ...
%     YLabel="Altitude (m)");
%
% x, y:
%   Numeric arrays: shared x, one y-column per signal.
%   Cell arrays:    individual x/y vectors per signal.
%
% filename:
%   Output filename without extension.
%   Use "" to skip export.

arguments
    x
    y
    labels = string.empty
    filename (1,1) string = ""
    opts.XLabel (1,1) string = "Time (s)"
    opts.YLabel (1,1) string = ""
    opts.Title (1,1) string = ""
    opts.WidthCm (1,1) double {mustBePositive} = 16
    opts.HeightCm (1,1) double {mustBePositive} = 5
    opts.XLim (1,2) double = [-inf inf]
    opts.YLim (1,2) double = [-inf inf]
    opts.Grid (1,1) logical = true
    opts.GridColor (1,3) double {mustBeGreaterThanOrEqual(opts.GridColor,0),mustBeLessThanOrEqual(opts.GridColor,1)} = [0.85 0.85 0.85]
    opts.GridAlpha (1,1) double {mustBeGreaterThanOrEqual(opts.GridAlpha,0),mustBeLessThanOrEqual(opts.GridAlpha,1)} = 1
    opts.GridLineStyle (1,1) string = "-"
    opts.MinorGrid (1,1) logical = false
    opts.LegendLocation (1,1) string = "best"
    opts.OutputDir (1,1) string = "figures"
    opts.SaveFig (1,1) logical = false
    opts.PlotTypes (1,:) string = "line"
    opts.MarkerSize (1,1) double {mustBePositive} = 8
    opts.YAxis (1,:) string = "left"
    opts.YLabelRight (1,1) string = ""
    opts.YLimRight (1,2) double = [-inf inf]
    % Parameter sweep styling
    opts.SweepMode (1,1) logical = false
    opts.SweepValues (1,:) double = []
    opts.SweepLabel (1,1) string = ""
    opts.SweepColor (1,3) double = [0 0.447 0.741]
    opts.SweepReferenceIndex (1,1) double = 0
    opts.SweepArrow (1,1) logical = true
    opts.GridLineWidth (1,1) double {mustBePositive} = 0.3
end

%% Normalize input data
if isnumeric(y)
    if ~isnumeric(x) || ~isvector(x)
        error("For numeric y, x must be a numeric vector.");
    end

    x = x(:);
    if isvector(y)
        y = y(:);
    end

    if size(y,1) ~= numel(x)
        error("Rows of y must match the length of x.");
    end

    n = size(y,2);
    X = repmat({x}, 1, n);
    Y = arrayfun(@(k) y(:,k), 1:n, ...
        'UniformOutput', false);

elseif iscell(y)
    n = numel(y);

    if iscell(x)
        if numel(x) ~= n
            error("x and y cell arrays must have equal length.");
        end
        X = x;
    elseif isnumeric(x) && isvector(x)
        X = repmat({x}, 1, n);
    else
        error("Invalid x input.");
    end

    Y = y;
else
    error("y must be numeric or a cell array.");
end

for k = 1:n
    if ~isnumeric(X{k}) || ~isnumeric(Y{k}) || ...
            ~isvector(X{k}) || ~isvector(Y{k}) || ...
            numel(X{k}) ~= numel(Y{k})
        error("Signal %d has invalid or mismatched data.", k);
    end

    X{k} = X{k}(:);
    Y{k} = Y{k}(:);
end

if ~isempty(labels) && numel(labels) ~= n
    error("Number of labels must equal number of signals.");
end

%% Project color palette
colors = [
    0.350 0.350 0.350;  % Gray
    0.000 0.447 0.698;  % Blue
    0.8 0.3 0.000;      % orange
    0.000 0.620 0.451;  % Green
    0.494 0.314 0.627;  % Purple
    0.350 0.350 0.350;  % Gray
    0.800 0.475 0.655;  % Pink
];

styles = {'--', '-', '-', '-', '-', '-', '-'};

%% Create figure
fig = figure( ...
    'Color', 'w', ...
    'Units', 'centimeters', ...
    'Position', [3 3 opts.WidthCm opts.HeightCm], ...
    'Renderer', 'painters');

ax = axes('Parent', fig);
hold(ax, 'on');

%% Plot signals

%% Plot signals

% Expand a single plot type to all datasets

%% Plot signals

plotTypes = opts.PlotTypes;
if isscalar(plotTypes)
    plotTypes = repmat(plotTypes, 1, n);
end

yAxes = opts.YAxis;
if isscalar(yAxes)
    yAxes = repmat(yAxes, 1, n);
end

if numel(plotTypes) ~= n || numel(yAxes) ~= n
    error("PlotTypes and YAxis must match the number of datasets.");
end

useRightAxis = any(yAxes == "right");

%% Prepare sweep colors

sweepColors = zeros(n, 3);

if opts.SweepMode

    refIdx = opts.SweepReferenceIndex;

    if refIdx ~= 0 && ...
            (refIdx < 1 || refIdx > n || refIdx ~= floor(refIdx))
        error("Invalid SweepReferenceIndex.");
    end

    % All datasets except the reference
    sweepIdx = setdiff(1:n, refIdx, 'stable');
    nSweep = numel(sweepIdx);

    if numel(opts.SweepValues) ~= nSweep
        error("SweepValues must have one value per sweep curve.");
    end

    if any(~isfinite(opts.SweepValues))
        error("SweepValues must be finite.");
    end

    % Rank curves by increasing parameter value
    [~, order] = sort(opts.SweepValues);

    % Evenly spaced shades, light -> dark
    if nSweep == 1
        darkness = 1;
    else
        darkness = linspace(0.30, 1, nSweep);
    end

    baseColor = opts.SweepColor;

    if any(baseColor < 0 | baseColor > 1)
        error("SweepColor components must be in [0,1].");
    end

    for j = 1:nSweep
        idx = sweepIdx(order(j));
        alpha = darkness(j);

        % Blend base color with white
        sweepColors(idx,:) = ...
            (1-alpha)*[1 1 1] + alpha*baseColor;
    end
end

%% Draw datasets

for k = 1:n

    if useRightAxis
        yyaxis(ax, char(yAxes(k)));
    end

    if opts.SweepMode

        if k == opts.SweepReferenceIndex
            % Reference: black dashed line
            color = [0.15 0.15 0.15];
            lineStyle = '--';
            lineWidth = 1.3;
        else
            % Parameter sweep: progressively darker curves
            color = sweepColors(k,:);
            lineStyle = '-';
            lineWidth = 1.5;
        end

    else
        % Original makePlot styling
        colorIndex = mod(k-1, size(colors,1)) + 1;
        styleIndex = mod(k-1, numel(styles)) + 1;

        color = colors(colorIndex,:);
        lineStyle = styles{styleIndex};
        lineWidth = 1.4;
    end

    switch plotTypes(k)

        case "scatter"
            scatter(ax, X{k}, Y{k}, ...
                opts.MarkerSize, color, 'filled');

        case "line"
            plot(ax, X{k}, Y{k}, ...
                'Color', color, ...
                'LineStyle', lineStyle, ...
                'LineWidth', lineWidth);

        case "line+markers"
            plot(ax, X{k}, Y{k}, ...
                'Color', color, ...
                'LineStyle', lineStyle, ...
                'LineWidth', lineWidth, ...
                'Marker', '.', ...
                'MarkerSize', 8);
        case "stairs"
        stairs(ax, X{k}, Y{k}, ...
            'Color', color, ...
            'LineStyle', lineStyle, ...
            'LineWidth', lineWidth);

        otherwise
            error("Unknown plot type: %s", plotTypes(k));
    end
end



%% Axes formatting
set(ax, ...
    'FontName', 'Times New Roman', ...
    'FontSize', 9, ...
    'LineWidth', 0.8, ...
    'TickDir', 'out', ...
    'Box', 'off', ...
    'Layer', 'bottom', ...
    'XColor', [0.15 0.15 0.15]);

% , ...
%     'YColor', [0.15 0.15 0.15]

xlabel(ax, opts.XLabel, ...
    'FontName', 'Times New Roman', ...
    'FontSize', 10, ...
    'Interpreter', 'tex');



%% Y-axis formatting

if useRightAxis
    % Left Y-axis
    yyaxis(ax, 'left');

    ylabel(ax, opts.YLabel, ...
        'FontName', 'Times New Roman', ...
        'FontSize', 10);

    if all(isfinite(opts.YLim))
        ylim(ax, opts.YLim);
    end

    % Right Y-axis
    yyaxis(ax, 'right');

    ylabel(ax, opts.YLabelRight, ...
        'FontName', 'Times New Roman', ...
        'FontSize', 10);

    if all(isfinite(opts.YLimRight))
        ylim(ax, opts.YLimRight);
    end

    % Neutral axis colors
    ax.YAxis(1).Color = [0.15 0.15 0.15];
    ax.YAxis(2).Color = [0.15 0.15 0.15];

    % Return to left axis
    yyaxis(ax, 'left');

else
    ylabel(ax, opts.YLabel, ...
        'FontName', 'Times New Roman', ...
        'FontSize', 10);

    if all(isfinite(opts.YLim))
        ylim(ax, opts.YLim);
    end
end


%% Grid formatting
% Apply after yyaxis setup so both axes are configured before export.
if opts.Grid
    grid(ax, 'on');
    ax.GridColor = opts.GridColor;
    ax.GridAlpha = opts.GridAlpha;
    ax.GridLineStyle = char(opts.GridLineStyle);
    ax.GridLineWidth = opts.GridLineWidth;

    if opts.MinorGrid
        ax.XMinorGrid = 'on';
        ax.YMinorGrid = 'on';
    else
        ax.XMinorGrid = 'off';
        ax.YMinorGrid = 'off';
    end
else
    grid(ax, 'off');
    ax.XMinorGrid = 'off';
    ax.YMinorGrid = 'off';
end

%% Legend

if ~opts.SweepMode && ~isempty(labels)
    lgd = legend(ax, cellstr(labels), ...
        'Location', char(opts.LegendLocation), ...
        'Box', 'off', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 9, ...
        'Interpreter', 'tex');

    lgd.AutoUpdate = 'off';
end

%% Parameter sweep annotation

if opts.SweepMode && opts.SweepArrow && ...
        strlength(opts.SweepLabel) > 0

    % Place inside the plotting area
    text(ax, 0.45, 0.55, ...
        opts.SweepLabel + " \uparrow", ...
        'Units', 'normalized', ...
        'HorizontalAlignment', 'right', ...
        'VerticalAlignment', 'middle', ...
        'FontName', 'Times New Roman', ...
        'FontSize', 12, ...
        'Color', [0.2 0.2 0.2], ...
        'Interpreter', 'tex');
end

%% Export
if strlength(filename) > 0
    if ~isfolder(opts.OutputDir)
        mkdir(opts.OutputDir);
    end

    basePath = fullfile(opts.OutputDir, filename);

    % Vector PDF for LaTeX
    exportgraphics(fig, basePath + ".pdf", ...
        'ContentType', 'vector', ...
        'BackgroundColor', 'white');

    % Editable MATLAB figure
    if opts.SaveFig
        savefig(fig, basePath + ".fig");
    end

    fprintf("Exported: %s.pdf\n", basePath);
end

end
