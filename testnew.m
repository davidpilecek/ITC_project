
%%
clc;clear;close all
t = readtable("NEW125.csv");

time = (t.us - t.us(1)) / 1e6;

plot(t.pitch_target_deg)
hold on
plot(t.pitch_deg)

figure
plot(t.range_raw_height_m)
hold on
plot(t.height_measured_m)



% 
% figure
% plot(t.yaw_rate_dps)
% hold on
% plot(t.yaw_rate_target_dps)

%%
clc;clear;close all
t = readtable("YRT031.csv");

time = (t.us - t.us(1)) / 1e6;

plot(t.pitch_target_deg)
hold on
plot(t.pitch_deg)

%%
labels = ["Reference", "Pitch"];
makePlot({time, time}, ...
         {t.pitch_target_deg, t.pitch_deg}, ...
         labels, "pitch_oscill_test", ...
         HeightCm=6,WidthCm =16,...
         YLabel="Pitch (deg)");

%%
clc;clear;close all
t = readtable("NEW108.csv");
time = (t.us - t.us(1)) / 1e6;

% mode = t.vehicle_mode;


%
close all

plot(time, t.pitch_deg)
hold on
plot(time, t.pitch_target_deg)

figure
stairs(time, t.height_request_m)
hold on
stairs(time, t.height_target_m)
hold on
stairs(time, t.height_measured_m)
legend("req", "target", "height")

figure
plot(t.yaw_rate_target_dps)
hold on
plot(t.yaw_rate_dps)

%%

bar = t.baro_corr_m - t.baro_corr_m(1);

figure
plot(time, bar)
hold on
plot(time, t.height_measured_m)
hold on
plot(time, t.range_raw_height_m)


%%
figure
plot(t.height_effort_req_N)

figure
plot(t.collective_alloc_weight)

%%
close all

figure
plot(time, t.pitch_deg)
hold on
plot(time, t.pitch_target_deg)

figure
plot(time, t.roll_deg)
hold on
plot(time, t.roll_target_deg)



%%
figure
plot(t.height_request_m)
yyaxis right
hold on
plot(t.throttle_us)
% legend("thro)

figure
plot(t.height_request_m)
hold on
plot(t.height_target_m)

figure
plot(t.height_effort_req_N)
hold on
plot(t.height_commit_N)

figure

plot(t.height_request_m)
hold on
plot(t.height_target_m)
yyaxis right
hold on
plot(t.height_effort_req_N)


figure
plot(t.collective_req_weight)
hold on
plot(t.collective_alloc_weight)

% pitch_test = timeseries()

%%
clear;clc;
close all

t = readtable("CAT059.csv");

display(t.heading_wc(1));

figure
plot(t.yaw_rate_dps)
hold on
plot(t.heading_target_deg)

figure
plot(t.speed_target_mps)
hold on
plot(t.speed_imu_mps)