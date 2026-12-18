%% rebuildFigureGrids.m
% Add publication-style grids to existing editable MATLAB .fig figures.
% MATLAB R2023a compatible. Originals remain untouched.
clearvars; clc;

figureDir = 'C:\Users\David\Documents\MATLAB\S5\ITC_project\figures\simulation_noise';
outputDir = fullfile(figureDir, 'with_grid');
if ~isfolder(outputDir), mkdir(outputDir); end

% Grid appearance
GRID_COLOR = [0.85 0.85 0.85];
GRID_ALPHA = 1;
GRID_STYLE = '-';
SAVE_EDITABLE_FIG = true;

files = dir(fullfile(figureDir, '*.fig'));
fprintf('Found %d editable figures in %s\n', numel(files), figureDir);

nSuccess = 0;
nFailed = 0;
for i = 1:numel(files)
    name = files(i).name;
    [~, stem] = fileparts(name);
    fig = [];
    try
        fig = openfig(fullfile(figureDir, name), 'invisible');
        axesList = findall(fig, 'Type', 'axes');
        edited = 0;
        for j = 1:numel(axesList)
            ax = axesList(j);
            % Skip legends and colorbars (some versions represent them differently)
            if isa(ax, 'matlab.graphics.illustration.Legend') || ...
                    isa(ax, 'matlab.graphics.illustration.ColorBar')
                continue;
            end
            ax.XGrid = 'on';
            ax.YGrid = 'on';
            ax.GridColor = GRID_COLOR;
            ax.GridAlpha = GRID_ALPHA;
            ax.GridLineStyle = GRID_STYLE;
            ax.Layer = 'bottom';
            edited = edited + 1;
        end
        if edited == 0
            fprintf('[SKIP] %s: no conventional axes found\n', name);
            close(fig);
            continue;
        end
        drawnow;
        exportgraphics(fig, fullfile(outputDir, [stem '.pdf']), ...
            'ContentType', 'vector', 'BackgroundColor', 'white');
        if SAVE_EDITABLE_FIG
            savefig(fig, fullfile(outputDir, name));
        end
        nSuccess = nSuccess + 1;
        fprintf('[OK]   %s (%d axes)\n', name, edited);
    catch ME
        nFailed = nFailed + 1;
        fprintf(2, '[FAIL] %s: %s\n', name, ME.message);
    end
    if ~isempty(fig) && isgraphics(fig)
        close(fig);
    end
end
fprintf('\nFinished: %d updated, %d failed. Output: %s\n', ...
    nSuccess, nFailed, outputDir);

if isempty(files)
    fprintf(['No .fig files found. Existing PDF files cannot reliably be ' ...
        'reconstructed as MATLAB plots. Re-run the original plotting ' ...
        'scripts using the updated makePlot.m.\n']);
end
