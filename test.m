%%
close all;
clc;
clear;

discrete_u = load("discrete_u.mat").ans;
discrete_z = load("discrete_z.mat").ans;

cont_u = load("cont_u.mat").ans;
cont_z = load("cont_z.mat").ans;

trim = @(ts) getsamples(ts, find(ts.Time >= 2 & ts.Time <= 4.5));

discrete_u = trim(discrete_u);
discrete_z = trim(discrete_z);
cont_u     = trim(cont_u);
cont_z     = trim(cont_z);

time_du = discrete_u.Time - discrete_u.Time(1);
time_dz = discrete_z.Time - discrete_z.Time(1);

time_cu = cont_u.Time - cont_u.Time(1);
time_cz = cont_z.Time - cont_z.Time(1);

stairs(time_cu, cont_u.Data)
hold on
stairs(time_du, discrete_u.Data)

figure
stairs(time_cz, cont_z.Data)
hold on
stairs(time_dz, discrete_z.Data)


%%

labels = ["Continuous time", "Discrete time, \omega_{CL}\cdot Ts = 0.07"];

makePlot({time_cu, time_du}, ...
         {cont_u.Data, discrete_u.Data}, ...
         labels, "cont_vs_disc_u", ...
         PlotTypes="stairs", YLabel="Control signal");

makePlot({time_cz, time_dz}, ...
         {cont_z.Data, discrete_z.Data}, ...
         labels, "cont_vs_disc_z", ...
         PlotTypes="stairs", YLabel="Height (m)");


%%

close all;

td_r = load("TD_r.mat").ans;
td_dr = load("TD_dr.mat").ans;
td_in = load("TD_in.mat").ans;

figure
stairs(td_in.Time, td_in.Data)
hold on
stairs(td_r.Time, td_r.Data)

figure
stairs(td_in.Time, td_in.Data)
hold on
stairs(td_dr.Time, td_dr.Data)

labels = ["Input", "Output"];

makePlot({td_in.Time, td_r.Time}, ...
         {td_in.Data, td_r.Data}, ...
         labels, "td_ref", ...
         PlotTypes="stairs", YLabel="", YLim=[0 1]);

makePlot({td_in.Time, td_dr.Time}, ...
         {td_in.Data, abs(td_dr.Data)}, ...
         labels, "td_dref", ...
         PlotTypes="stairs", YLabel="");

%%

T = readtable('RUN0005.csv','HeaderLines',0,'ReadVariableNames',true);

throttle = T.dshot_command;
rpm = T.shaft_rpm;
time = T.time_s;

throttle = rescale(throttle, 0, max(rpm));

figure
plot(time, throttle);
hold on
plot(time, rpm);
grid on;


%%
T = readtable("RUN0005.csv");

% Input and output as column vectors
u = double(T.dshot_command);
y = double(T.shaft_rpm);

% Preserve missing measurements as NaN—do not delete those rows
y(T.rpm_valid == 0) = NaN;

% Check for missing sample rows
assert(all(diff(T.sequence) == 1), ...
    "Missing sample rows detected; restore the time grid before identification.");

% Inspect actual timing
t = (double(T.time_us) - double(T.time_us(1))) * 1e-6;
Ts = 0.002;

fprintf("Sample interval: min %.3f, median %.3f, max %.3f ms\n", ...
    1000*min(diff(t)), 1000*median(diff(t)), 1000*max(diff(t)));

% Create identification dataset
data = iddata(y, u, Ts);
data.InputName  = {'DShot command'};
data.InputUnit  = {'counts'};
data.OutputName = {'Motor speed'};
data.OutputUnit = {'rpm'};
data.TimeUnit   = 'seconds';
data.InterSample = 'zoh';  % Commands are held constant between updates


t = data.SamplingInstants;
idx = find(t >= 14.7 & t <= 49.5);

data_cut = data(idx);
data_cut.Tstart = 0;  % Reset the cropped time axis

plot(data_cut);

plot(data);