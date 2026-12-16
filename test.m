%%
clc;clear;close all

adrc_h = load("adrc_h.mat").ans;
pid_h = load("pid_h.mat").ans;
ref_h = load("ref_h.mat").ans;

e_adrc = adrc_h.Data - ref_h.Data;
e_pid = pid_h.Data - ref_h.Data;

t = ref_h.Time;

figure
plot(e_adrc)
hold on
plot(e_pid)
grid on
legend("ADRC error", "PID error")
xlabel("Sample")
ylabel("Tracking error")


RMSE_adrc = sqrt(mean(e_adrc.^2))
IAE_adrc = trapz(t, abs(e_adrc))

RMSE_pid = sqrt(mean(e_pid.^2))
IAE_pid = trapz(t, abs(e_pid))

%%
clc;clear;close all

T = readtable('CAT019.csv');

figure
plot(T.heading_target_deg)
hold on
plot(T.heading_deg)

figure
plot(T.yaw_alloc_Nm)
hold on
plot(T.yaw_req_Nm)
legend("allocated", "requested")

%%

pid_u = load("pid_u.mat").ans;
adrc_u = load("adrc_u.mat").ans;

figure
plot(pid_u.Data(:, 1))
hold on
plot(adrc_u.Data(:, 1))
legend("pid", "adrc")

%%
clc;clear;close all

T = readtable('NEW014.csv');

% T = T(1:end-90, :);

time = (T.us - T.us(1)) / 1e6;

% plot(time, T.roll_deg)
% hold on
% plot(time, T.roll_ref_deg)
% legend("roll", "ref")
% 
% figure
% plot(time, T.pitch_deg)
% hold on
% plot(time, T.pitch_ref_deg)
% legend("pitch", "ref")
% 
% figure
% plot(T.esc_current_A)
% 
% figure
% plot(T.collective_alloc_weight)
% hold on
% plot(T.collective_req_weight)

% 
figure
plot(time, T.yaw_rate_target_dps)
hold on
plot(time, T.yaw_rate_dps)
hold on
% plot(time, T.relative_yaw_deg)
legend("ref", "rate", "yaw")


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