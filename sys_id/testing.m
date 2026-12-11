%% 10/12 flight

clc;clear;close all;

data = readtable('NEW006.csv');

roll = data.roll_deg;
curr = data.esc_current_A;
roll_req = data.roll_req_Nm;
roll_alloc = data.roll_alloc_Nm;
roll_target = data.roll_target_deg;
time = (data.us - data.us(1)) / 1e6;

plot(time, curr)
figure
plot(time, roll)
yyaxis left
hold on
plot(time, roll_target)


%%
clc;clear;close all;

test1 = readtable('ATT112.csv');

%%
% plot(test1.roll_deg)
% hold on
% 
% plot(test1.relative_yaw_deg)
% 
% hold on
% plot(test1.pitch_deg)

% legend("pitch req", "pitch")

figure
plot(test1.roll_deg)
% yyaxis left
hold on
plot(test1.roll_target_deg)
legend("roll", "ref")

figure
plot(test1.pitch_deg)
% yyaxis left
hold on
plot(test1.pitch_target_deg)
legend("pitch", "ref")

% figure
% plot(test1.throttle_us)
% yyaxis right
% hold on
figure
plot(test1.collective_req_weight)

kf = 1.5715e-06;

o1 = test1.FL_erpm *2*pi /60;
o2 = test1.FR_erpm *2*pi /60;
o3 = test1.RL_erpm *2*pi /60;
o4 = test1.RR_erpm *2*pi /60;

coll_thrust = kf * (o1.^ 2 + o2.^ 2 + ...
    o3.^ 2 + o4.^ 2)/9.81;



hold on
plot(coll_thrust)
%%

FLIGHT_MAX_COMMAND = 2000;
MOTOR_COUNT = 4;

THRUST_N_PER_RAW_DSHOT_SQ = 2.0447e-6;
MASS_KG = 0.7;
WEIGHT_N = MASS_KG * 9.81;


% maxCollectiveWeight = MOTOR_COUNT * THRUST_N_PER_RAW_DSHOT_SQ * FLIGHT_MAX_COMMAND * FLIGHT_MAX_COMMAND  / WEIGHT_N
    
% collectiveWeight = throttle * maxCollectiveWeight; split of 

% THROTTLE_LOW_US = 1050;

% throttle = clampValue(float(rc.throttleUs - cfg::THROTTLE_LOW_US) / (throttleHighUs - cfg::THROTTLE_LOW_US), 0.0f, 1.0f);
% throttle [0 1]


% figure
% plot(test1.height_effort_req_N/10)
% hold on
% plot(test1.height_measured_m)

%%
max_RPM = 138284 / 7;

max_rad_s = max_RPM * 2 * pi / 60;

Kf = 1.5715e-06;
g = 9.81;

Tmax = (max_rad_s)^2 * Kf / g;

m_prop = 0.01;
W = 1.34 + 4*m_prop;

4*Tmax / W

%%

clc;clear;close all;

% bench 2 and 3 with RL0006
% bench 1 with RL0001

bench = readtable('bench3.csv','HeaderLines',0,'ReadVariableNames',true);
sd = readtable('RL0001.csv','HeaderLines',0,'ReadVariableNames',true);

bench(1:1000,:) = [];
bench(end-359:end,:) = [];

sd(1:190,:) = [];
% sd(end-350:end,:) = [];

thrust = bench.Thrust_kgf_;
thrust = lowpass(thrust, 0.3);

torque = bench.Torque_N_m_;
time = bench.Time_s_;
time = time - time(1);

Fs = 20;                        % desired sample rate [Hz]
time = time(:);
thrust = thrust(:);

[time, idx] = sort(time);
thrust = thrust(idx);           % keep measurements paired with timestamps

t = time;
x = thrust;

t_uniform = (t(1):1/Fs:t(end)).';
x_uniform = interp1(t, x, t_uniform, 'linear');

teensy_time = sd.time_ms - sd.time_ms(1);
teensy_time = teensy_time / 1000;

rl_erpm_tru = sd.rl_erpm / 7;
teensy_eRPM2 = rl_erpm_tru .^ 2;

teensy_eRPM_scaled = teensy_eRPM2 / 6.32^11;
teensy_optical = sd.optical_rpm;

teensy_dshot = sd.rl_dshot .^ 2;
teensy_dshot = teensy_dshot / 1000000;

% figure
% plot(t_uniform, x_uniform);
% hold on
% plot(t_uniform, teensy_eRPM_scaled);
% legend("thrust", "eRPM")

% t = t_uniform(:);
% a = double(x_uniform(:));
% b = double(teensy_eRPM2(:));
% assert(numel(t) == numel(a) && numel(a) == numel(b), ...
%     'Both signals must match the shared time vector.');
% inWindow = t >= 5 & t <= 18;
% valid = inWindow & isfinite(a) & isfinite(b) & b ~= 0;
% assert(any(valid), 'No valid signal pairs between 5 and 18 seconds.');
% meanRatio = mean(a(valid) ./ b(valid));
% fprintf('Mean signal1/signal2 = %.6g (%d of %d samples used)\n', ...
%     meanRatio, nnz(valid), nnz(inWindow));

max(thrust)