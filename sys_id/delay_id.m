%%
clc;clear;close all;

sd = readtable('d4/RL0037.CSV');

% Fs = 200;
Ts = 0.05;

sd(1:100,:) = [];
sd(end-200:end,:) = [];
t = (sd.time_ms - sd.time_ms(1)) / 1000;

command = sd.rl_dshot - sd.rl_dshot(1);
erpm = abs(sd.rl_erpm - sd.rl_erpm(1) );

plot(command)

sys0 = idtf([nan],[1 nan]);
sys0.Structure.IODelay.Value = 0.03; % initial guess
sys0.Structure.IODelay.Maximum = 1; % maximum allowable value for delay 
sys0.Structure.IODelay.Free = true; % treat delay as estimatable quantity


%%
data = iddata(erpm(:), command(:), Ts);
% sys = tfest(data, sys0)

delayest(data)

compare(data, sys);

figure
yyaxis left
plot(command)
ylim([0 210])

yyaxis right
plot(erpm)
ylim([0 25000])

%%

[fig, ax] = makePlot(t, [command, erpm], ...
    ["Command", "Motor speed"], ...
    "motor_step_response", ...
    XLabel="Time (s)", ...
    YLabel="Command", ...
    YLabelRight="Motor speed (rpm)", ...
    YAxis=["left", "right"], ...
    PlotTypes=["line", "line"], ...
    YLim=[-10 210], ...
    YLimRight=[-1000 25000]);