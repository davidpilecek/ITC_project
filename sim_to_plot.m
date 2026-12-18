close all;clc;

% Select time interval [s]
t_start = 2;
t_end   = 17.7;

% Load simulation data
sim = load("102_sim.mat").ans;

sim_time  = sim.Time;
sim_pitch = sim.Data(:, 2);
sim_roll  = sim.Data(:, 1);
sim_yawrate = sim.Data(:, 3);
sim_height = sim.Data(:, 4);

% Load experimental data
t = readtable("NEW102.csv");
time = (t.us - t.us(1)) / 1e6;

% Trim simulation data
idx_sim = sim_time >= t_start & sim_time <= t_end;

sim_time  = sim_time(idx_sim);
sim_pitch = sim_pitch(idx_sim);
sim_roll  = sim_roll(idx_sim);
sim_yawrate = sim_yawrate(idx_sim);
sim_height  = sim_height(idx_sim) / 1.225;

% Trim experimental data
idx = time >= t_start & time <= t_end;

t = t(idx, :);
time = time(idx);

figure
plot(sim_time, sim_yawrate)
hold on
plot(time, t.yaw_rate_dps)
legend("sim", "drone")
xlabel("Time [s]")
ylabel("yawrate [deg/s]")
grid on

figure
plot(time, t.yaw_rate_dps)
hold on
plot(sim_time, sim_yawrate)
legend("sim", "drone")
xlabel("Time [s]")
ylabel("yawrate [deg/s]")
grid on

fs = 1 / median(diff(time));
fs_sim = 1 / median(diff(sim_time));

sim_yawrate_filtered = lowpass(sim_yawrate, 5, fs_sim);
t_yawrate_f = lowpass(t.yaw_rate_dps, 5, fs);

figure
plot(sim_time, sim_yawrate_filtered)
hold on
plot(time, t_yawrate_f)
legend("sim", "drone")
xlabel("Time [s]")
ylabel("yawrate [deg/s]")
grid on

%%



%%
figure
plot(time, t.height_measured_m - 0.18)
yyaxis left
hold on
plot(time, t.pitch_deg)
% Plot pitch
figure
plot(sim_time, sim_pitch)
hold on
plot(time, t.pitch_deg)
legend("sim", "drone")
xlabel("Time [s]")
ylabel("Pitch [deg]")
grid on

% Plot roll
figure
plot(sim_time, sim_roll)
hold on
plot(time, t.roll_deg)
legend("sim", "drone")
xlabel("Time [s]")
ylabel("Roll [deg]")
grid on

sim_height = sim_height/0.815;
height_meas = t.height_measured_m - 0.18;
height_ref = t.height_request_m*0.76;

figure
plot(time, height_ref)
hold on
plot(time, height_meas)
hold on
plot(sim_time, sim_height)
%%
close all
figure
plot(time, t.height_request_m/1.225)
hold on
plot(sim_time, sim_height)
hold on
plot(time, t.height_measured_m - 0.18)
legend("sim", "drone")
xlabel("Time [s]")
ylabel("yawrate [deg/s]")
grid on

%%

figure
plot(sim_time, sim_roll)
hold on
plot(time, t.roll_deg)
legend("sim", "drone")
xlabel("Time [s]")
ylabel("Roll [deg]")
grid on

%%
labels = ["Reference", "Simulation", "IMU"];
makePlot({time, sim_time, time}, ...
         {t.pitch_ref_deg, sim_pitch, t.pitch_deg }, ...
         labels, "pitch_sim_compare", ...
         HeightCm=6,WidthCm =16,...
         YLabel="Pitch (deg)");
%%
labels = ["Reference", "Simulation", "IMU"];
makePlot({time, sim_time, time}, ...
         {t.roll_ref_deg, sim_roll, t.roll_deg }, ...
         labels, "roll_sim_compare", ...
         HeightCm=6,WidthCm =16,...
         YLabel="Roll (deg)");

%%
labels = ["Reference", "Simulation", "IMU"];
makePlot({time, sim_time, time}, ...
         {t.yaw_rate_target_dps, sim_yawrate, t.yaw_rate_dps}, ...
         labels, "yaw_sim_compare", ...
         HeightCm=6,WidthCm =16,...
         YLabel="Yaw Rate (deg/s)");

%%
labels = ["Reference", "Simulation", "Height"];
makePlot({time, sim_time, time}, ...
         {height_ref, sim_height, height_meas}, ...
         labels, "height_control_sim", ...
         HeightCm=7,WidthCm =16,...
         YLabel="Height (m)");

%%
labels = ["Reference", "Height"];
makePlot({time, time}, ...
         {t.height_target_m, t.height_measured_m}, ...
         labels, "height_control", ...
         HeightCm=6,WidthCm =16,...
         YLabel="Height (m)");
% 
% sim_height = sim_height/0.815;
% height_meas = t.height_measured_m - 0.18;
% height_ref = t.height_request_m*0.76;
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

labels = ["Input", "Reference from TD "];

makePlot({td_in.Time, td_r.Time}, ...
         {td_in.Data, td_r.Data}, ...
         labels, "td_ref", ...
         PlotTypes="stairs", YLabel="", YLim=[0 1]);

%%
makePlot({td_dr.Time}, ...
         {abs(td_dr.Data)}, ...
         "Derivative of reference from TD", "td_dref", ...
         PlotTypes="stairs", YLabel="");
%%


clc;clear;close all

index = {0, 1, 5, 10, 20, 40};

figure
plot(load("ref_height_m0.mat").ans)
hold on
for i = 1:6

    const = index{i};
    filename = sprintf("adrc_height_m%d.mat", const);
    display(filename)
    plot(load(filename).ans)
    hold on
end

figure
plot(load("ref_height_m0.mat").ans)
hold on
for i = 1:6
    const = index{i};
    filename = sprintf("pid_height_m%d.mat", const);
    display(filename)
    plot(load(filename).ans)
    hold on
end

%%
close all;

figure
plot(load("pid_contr_m0.mat").ans)
hold on
plot(load("pid_contr_m1.mat").ans)
hold on
plot(load("pid_contr_m5.mat").ans)
hold on
plot(load("pid_contr_m10.mat").ans)
hold on
plot(load("pid_contr_m20.mat").ans)
hold on
plot(load("pid_contr_m40.mat").ans)

figure
plot(load("adrc_contr_m0.mat").ans)
hold on
plot(load("adrc_contr_m1.mat").ans)
hold on
plot(load("adrc_contr_m5.mat").ans)
hold on
plot(load("adrc_contr_m10.mat").ans)
hold on
plot(load("adrc_contr_m20.mat").ans)
hold on
plot(load("adrc_contr_m40.mat").ans)

%%

clc; clear; close all;

% Configuration

massChanges = [0 1 5 10 20 40];
controllers = ["pid", "adrc"];

ref = load("ref_height_m0.mat").ans;

%% Plot controller responses


for c = controllers

    % Reference first
    t = {ref.Time(:)};
    y = {ref.Data(:)};

    if c == "adrc"
        sweepColor = [0 0.447 0.741];   % Blue
    else
        sweepColor = [0.835 0.369 0];   % Orange
    end

    for m = massChanges

        filename = sprintf("%s_height_m%d.mat", c, m);
        ts = load(filename).ans;

        t{end+1} = ts.Time(:);
        y{end+1} = ts.Data(:);
    end

    % Parameter sweep plot
    makePlot(t, y, [], ...
        sprintf("%s_height_mass_sweep_stair", c), ...
        XLabel="Time (s)", ...
        YLabel="Control effort", ...
        XLim=[0 10], ...
        YLim=[0 1.3], ...
        WidthCm=14, ...
        HeightCm=8.5, ...
        SweepMode=true, ...
        SweepValues=massChanges, ...
        SweepLabel="c_{mass}", ...
        SweepReferenceIndex=1, ...
        SweepColor=sweepColor, ...
        PlotTypes = "stairs");

end

%%


clc; clear; close all;


% Configuration
massChanges = [0, 1, 5, 10, 20, 40];
controllers = ["adrc", "pid"];

% Reference signal
ref = load("ref_height_m0.mat").ans;

%% Generate comparison plots
for c = controllers

    % Initialize with reference
    t = {ref.Time(:)};
    y = {ref.Data(:)};
    labels = "Reference";

    % Load controller responses
    for i = 1:numel(massChanges)

        m = massChanges(i);
        filename = sprintf("%s_height_m%d.mat", c, m);

        ts = load(filename).ans;

        t{end+1} = ts.Time(:);
        y{end+1} = ts.Data(:);

        labels(end+1) = sprintf("c_{mass}=%d% ", m);
    end

    %% Plot using makePlot
    makePlot(t, y, labels, ...
        sprintf("%s_height_mass_comparison", c), ...
        XLabel="Time (s)", ...
        YLabel="Altitude (m)", ...
        XLim=[0 10], ...
        YLim=[0 1.05], ...
        PlotTypes="line", ...
        WidthCm=14, ...
        HeightCm=8.5, ...
        LegendLocation="best");
end

%%
clc;clear;close all

pid_h_traj = load("pid_height_traj.mat").ans;
adrc_h_traj = load("adrc_height_traj.mat").ans;
ref_h_traj = load("ref_height_traj.mat").ans;

labels = ["Reference", "PID", "ADRC"];

makePlot({ref_h_traj.Time, pid_h_traj.Time, adrc_h_traj.Time}, ...
         {ref_h_traj.Data, pid_h_traj.Data, adrc_h_traj.Data}, ...
         labels, "pid_adrc_height_comp", ...
          XLabel = "Time (s)", YLabel="Height (m)");

%%
clc;clear;close all

% pid_h_traj = load("pid_height_traj.mat").ans;
adrc_h_traj = load("adrc_height_step.mat").ans;
ref_h_traj = load("ref_height_step.mat").ans;

labels = ["Reference", "ADRC"];

makePlot({ref_h_traj.Time, adrc_h_traj.Time}, ...
         {ref_h_traj.Data, adrc_h_traj.Data}, ...
         labels, "adrc_height_step", ...
          XLabel = "Time (s)", YLabel="Height (m)");

%%
clc;clear;close all

pid_h_traj = load("pid_height_traj.mat").ans;
adrc_h_traj = load("adrc_height_traj.mat").ans;
ref_h_traj = load("ref_height_traj.mat").ans;

labels = ["Reference", "PID", "ADRC"];

makePlot({ref_h_traj.Time, pid_h_traj.Time, adrc_h_traj.Time}, ...
         {ref_h_traj.Data, pid_h_traj.Data, adrc_h_traj.Data}, ...
         labels, "pid_adrc_height_comp", ...
          XLabel = "Time (s)", YLabel="Height (m)");

%%
clc;clear;close all

roll_fb = load("roll_fb.mat").ans;
roll_nofb = load("roll_nofb.mat").ans;
roll_ref = load("roll_ref.mat").ans;


figure
plot(roll_ref)
hold on
plot(roll_nofb)
hold on
plot(roll_fb)

%%

labels = ["Reference", "No Delay Compensation", "With Delay Compensation"];

makePlot({roll_ref.Time, roll_nofb.Time, roll_fb.Time}, ...
         {roll_ref.Data, roll_nofb.Data, roll_fb.Data}, ...
         labels, "roll_delay_comp", ...
         PlotTypes="stairs", YLabel="Angle (deg)");

%%
makePlot({time_cz, time_dz}, ...
         {cont_z.Data, discrete_z.Data}, ...
         labels, "cont_vs_disc_z", ...
         PlotTypes="stairs", YLabel="Height (m)");

