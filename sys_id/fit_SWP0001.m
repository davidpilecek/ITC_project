%% Rear-left motor + ESC identification from applied DShot to shaft RPM
% Run this file in MATLAB. No optimization or system identification toolbox needed.
% Results and figures go beside this script. Change mass or kf for another build.
clearvars; close all; clc
out = fileparts(mfilename('fullpath'));
file = fullfile(out,'SWP0001.CSV');
if ~isfile(file), file = fullfile(getenv('USERPROFILE'),'Documents','SWP0001.CSV'); end
mass = 2.2;                     % kg, including hulls
kf = 1.58e-6;                   % N/(rad/s)^2
hover = sqrt(mass*9.81/(4*kf))*60/(2*pi);
band = 0.10;                    % step midpoint within 10 percent of hover
fitEnd = 0.40;                  % s, avoid slow battery drift later in each hold

%% Use actual applied command edges and mechanical RPM (already pole-pair corrected).
D = readtable(file,'TextType','string');
D = D(D.event=="sample",:);
t = D.time_us*1e-6;
u = D.RL_applied;
rpm = D.RL_shaft_rpm;
rpm(rpm<0 | rpm>60000) = NaN;
edge = find(diff(u)~=0)+1;
N = numel(edge);
A = nan(N,10);
curves = cell(N,1);
for i = 1:N
    k = edge(i);
    % Time zero is the first logged new command. Timing accuracy is about one sample.
    x = t-t(k);
    pre = x>=-0.20 & x<0 & isfinite(rpm);
    use = x>=0 & x<=fitEnd & isfinite(rpm);
    y0 = median(rpm(pre));
    tx = x(use); y = rpm(use);
    % First-order plus dead time. Profile the delay on a 1 ms grid.
    % For each tau, solve for the local final speed by linear least squares.
    % Startup may have missing RPM, so allow a longer delay search there.
    best = Inf;
    for L = 0:0.001:(0.040+0.160*(y0==0))
        [tau,sse] = fminbnd(@(q) loss(q,L,tx,y,y0),0.002,0.30);
        if sse < best
            best = sse;
            [~,dy] = loss(tau,L,tx,y,y0);
            p = [tau,L,dy];
        end
    end
    tau = p(1); L = p(2); dy = p(3);
    rmse = sqrt(best/numel(y));
    A(i,:) = [t(k),u(k-1),u(k),y0,y0+dy,y0+dy/2, ...
              1000*tau,1000*L,rmse,100*rmse/abs(dy)];
    show = x>=-0.050 & x<=fitEnd;
    xs = x(show);
    curves{i} = [xs*1000,rpm(show),y0+dy*(1-exp(-max(xs-L,0)/tau))];
end
R = array2table(A,'VariableNames',{'time_s','from','to','initialRPM','finalRPM', ...
    'midRPM','tau_ms','delay_ms','rmseRPM','errorPctOfStep'});
% Exclude startup and large changes even if the midpoint is near hover.
R.nearHover = abs(R.midRPM-hover)<=band*hover & R.to-R.from==100 & R.initialRPM>0;
H = R(R.nearHover,:);
disp(R)
fprintf('Hover %.0f RPM, local median tau %.2f ms, median delay %.2f ms\n', ...
    hover,median(H.tau_ms),median(H.delay_ms))
writetable(R,fullfile(out,'SWP0001_fits.csv'));

%% Compare measured samples and fitted curves. The overview includes every step.
for detail = [true false]
    if detail
        ids = find(R.nearHover); cols = 2; name = 'hover';
        if isempty(ids), continue; end
    else
        ids = (1:N)'; cols = 4; name = 'all';
    end
    rows = ceil(numel(ids)/cols);
    f = figure('Color','w','Position',[40 40 1120 max(420,240*rows)]);
    layout = tiledlayout(rows,cols,'TileSpacing','compact','Padding','compact');
    for j = 1:numel(ids)
        i = ids(j); c = curves{i};
        nexttile
        plot(c(:,1),c(:,2),'.','Color',[.06 .40 .70],'MarkerSize',8); hold on
        plot(c(:,1),c(:,3),'Color',[.88 .31 .06],'LineWidth',1.8);
        xline(0,':'); grid on; xlim([-50 400])
        title(sprintf('%d to %d  |  tau %.1f ms  |  L %.0f ms',R.from(i),R.to(i),R.tau_ms(i),R.delay_ms(i)),'FontSize',10)
    end
    title(layout,sprintf('Rear left   /   %s steps     •     measured RPM (blue) and fitted response (orange)',name))
    xlabel(layout,'Time from applied DShot change (ms)'); ylabel(layout,'Shaft speed (RPM)')
    exportgraphics(f,fullfile(out,['SWP0001_' name '.png']),'Resolution',135)
end

function [sse,dy] = loss(tau,L,t,y,y0)
    g = 1-exp(-max(t-L,0)/tau);
    dy = g\(y-y0);
    sse = sum((y-y0-dy*g).^2);
end
