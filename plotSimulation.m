%% PID versus ADRC - five separate figures from adrc_pid_compare
clc;clear;close all;
% Run after simulation. No workspace imports or changes to PID gains needed.
% Set dataDir to another folder to plot an archived run.
dataDir = fullfile(getenv('USERPROFILE'),'Documents','MATLAB','S5','ITC_project', 'sim_no_noise');
if ~isfile(fullfile(dataDir,'pid_h.mat')), dataDir = pwd; end
plotCfg.folder = dataDir;
plotCfg.output = fullfile(dataDir,'figures','simulation');
plotCfg.export = true;       % save vector PDFs and editable FIGs
plotCfg.window = [];         % [] for full run, or e.g. [2 5] in seconds
plotCfg.kf = 1.5715e-6;      % N/(rad/s)^2, match quad_params.m for this run
plotCfg.refType = "stairs";  % change to "line" for continuous trajectories

simFigures = plotRun(plotCfg);

function figs = plotRun(cfg)
    helperDir = fullfile(cfg.folder,'functions');
    if isfile(fullfile(helperDir,'makePlot.m'))
        oldPath = path;
        restorePath = onCleanup(@() path(oldPath));
        addpath(helperDir,'-begin');
    end
    assert(~isempty(which('makePlot')), 'Add your functions folder to the MATLAB path.');
    if cfg.export && ~isfolder(cfg.output), mkdir(cfg.output); end
    if ~isempty(cfg.window)
        validateattributes(cfg.window,{'numeric'},{'size',[1 2],'finite','increasing'});
    end

    keys = ["h","roll","pitch","yawrate","u"];
    names = ["height","roll","pitch","yawRate","controlEffort"];
    units = ["Height (m)","Roll (deg)","Pitch (deg)", ...
             "Yaw rate (deg/s)","Collective thrust (N)"];
    figs = struct;
    for k = 1:numel(keys)
        key = keys(k);
        [tp,yp] = readLog(cfg.folder,"pid_"+key);
        [ta,ya] = readLog(cfg.folder,"adrc_"+key);
        if key == "u"
            % Each column is a commanded squared motor speed. Do not square again.
            assert(size(yp,2)==4 && size(ya,2)==4, ...
                'Expected four motor commands in pid_u and adrc_u.');
            x = {tp,ta};
            y = {cfg.kf*sum(yp,2),cfg.kf*sum(ya,2)};
            labels = ["PID","ADRC"];
            types = ["stairs","stairs"];
        else
            [tr,yr] = readLog(cfg.folder,"ref_"+key);
            x = {tr,tp,ta};
            y = {yr,yp,ya};
            labels = ["Reference","PID","ADRC"];
            types = [cfg.refType,"line","line"];
        end

        % Delay export until the time limits and colours have been applied.
        [fig,ax] = makePlot(x,y,labels,"",YLabel=units(k),PlotTypes=types);
        fig.Name = char(names(k));
        figs.(names(k)) = fig;
        if k == 1
            % Axes children are in reverse plotting order (ADRC, PID, reference).
            adrcColor = ax.Children(1).Color;
            pidColor = ax.Children(2).Color;
        elseif key == "u"
            set(ax.Children(1),'Color',adrcColor,'LineStyle','-');
            set(ax.Children(2),'Color',pidColor,'LineStyle','-');
        end
        if isempty(cfg.window)
            xlim(ax,[min(cellfun(@(v)v(1),x)),max(cellfun(@(v)v(end),x))]);
        else
            xlim(ax,cfg.window);
        end
        if cfg.export
            base = fullfile(cfg.output,names(k));
            exportgraphics(fig,base+".pdf",'ContentType','vector','BackgroundColor','white');
            savefig(fig,base+".fig");
        end
    end
    if cfg.export, fprintf('Saved five PDF/FIG pairs in %s\n',cfg.output); end
end

function [t,y] = readLog(folder,name)
    file = fullfile(folder,name+".mat");
    assert(isfile(file),'Missing simulation log: %s',file);
    raw = load(file);
    vars = fieldnames(raw);
    if isfield(raw,name)
        s = raw.(name);
    elseif isfield(raw,'ans')
        s = raw.ans;
    elseif isscalar(vars)
        s = raw.(vars{1});
    else
        error('Cannot identify the signal in %s.',file);
    end
    if isa(s,'Simulink.SimulationData.Signal'), s = s.Values; end
    assert(isa(s,'timeseries'),'Expected a Simulink timeseries in %s.',file);
    t = double(s.Time(:));
    y = double(squeeze(s.Data));
    if ~s.IsTimeFirst && ~isvector(y), y = y.'; end
    if isvector(y), y = y(:); end
    assert(numel(t)>1 && all(isfinite(t)) && all(diff(t)>=0) && t(end)>t(1),...
        'Empty or invalid time range in %s. Finish the simulation first.',file);
    assert(ismatrix(y) && size(y,1)==numel(t),'Unexpected dimensions in %s.',file);
end
