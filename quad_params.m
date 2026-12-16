%% Vehicle parameters
clc;clear;

%
Ts = 0.001;
Ts_h = 0.05;

h = 0.10;               % Hull height [m]

hullArea = readtable('hull_heave_area.csv');

drag_draft_m = hullArea.draft_m;
drag_area_m2 = hullArea.twin_hull_projected_m2;

rho_air   = 1.225;      % Air density 
rho_water = 1000;       % Water density

Cd_water  = 1.0;        % Nominal heave drag coefficient [-]
CdA_air   = 0.0;        % Effective passive airframe drag area [m^2]

g = 9.81;               % Gravity 

Trot = 0.03;

% c_float = W/(rho_water*Area);
% z_float = h/2 - c_float;

init_h = 0.03;
end_h = 0.03;

km = 2.3077e-08;
kf = 1.5715e-06;
kf_dshot = 2.0447e-06;

% Max RPM
max_RPM = 25000;
max_rad_s = max_RPM * 2 * pi / 60;
max_rad_s_2 = max_rad_s ^ 2;

max_thrust = max_rad_s_2 * kf * 4;
max_torque = max_rad_s_2 * km * 4;

% UASV

W = 2.2;

Ixx = 0.0537;
Iyy = 0.0243;
Izz = 0.0701;

inertia_mx = [Ixx; Iyy; Izz;];

% TD parameters

r0_angle = 1000;
h0_angle = Ts*10;

r0_h = 10;
h0_h = Ts_h;

arm_L = 0.1175;

Alloc = [ kf,     kf,     kf,     kf;
          kf*arm_L,  -kf*arm_L,      -kf*arm_L,   kf*arm_L;
        -kf*arm_L,  -kf*arm_L,      kf*arm_L,   kf*arm_L;
          -km,    km,     -km,          km ];

K_alloc = Alloc \ diag([W, 1, 1, 1]);



% Height PID, parallel form with filtered derivative
pid_h.Kp = 30;
pid_h.Ki = 25;
pid_h.Kd = 12;

pid_h.Tf = 0.04;

% Discrete attitude PID, parallel form, Ts = 1 ms. Outputs in N*m.
% Roll and pitch errors in degrees. N = 1/Tf in the PID blocks.
pid_roll.Kp = 50 * Ixx * pi/180;
pid_roll.Ki = 6 * Ixx * pi/180;
pid_roll.Kd = 15 * Ixx * pi/180;
pid_roll.Tf = 0.012;

pid_pitch.Kp = 50 * Iyy * pi/180;
pid_pitch.Ki = 6 * Iyy * pi/180;
pid_pitch.Kd = 15 * Iyy * pi/180;
pid_pitch.Tf = 0.012;

% Yaw-rate error in deg/s. PI to avoid differentiating rate noise.
pid_yawRate.Kp = 8 * Izz * pi/180;
pid_yawRate.Ki = 3 * Izz * pi/180;
pid_yawRate.Kd = 0;
pid_yawRate.Tf = 0.02;

% Anti-windup tracking gains [1/s] for the clipped motor allocation.
pid_roll.Kt = 0.3;
pid_pitch.Kt = 0.1;
pid_yawRate.Kt = 2;

% Discrete-time ADRC, wc, kESO, b0
adrcD.z     = makeADRC_D(4.5, 3, 1/W, Ts_h);  % Applied thrust feedback in N
adrcD.roll      = makeADRC_D(7,  3,  (180/pi)*(1/Ixx), Ts);
adrcD.pitch     = makeADRC_D(7,  3,  (180/pi)*(1/Iyy), Ts);
adrcD.yaw       = makeADRC_D(3,  3,  (180/pi)*(1/Izz), Ts);
adrcD.yawRate   = makeADRC_D_firstOrder(5, 2.5,  (180/pi)*(1/Izz), Ts);
m_add_c = 2;

% adrcD.roll = makeADRC_D_halfGains(5,  2,  (180/pi)*(1/Ixx), Ts);
% adrcD.pitch = makeADRC_D_halfGains(5,  2,  (180/pi)*(1/Ixx), Ts);

% ss.h     = makeADRC_D_ss(3,  5,  1,     Ts_h);
% ss.roll  = makeADRC_D_ss(5,  4,  (180/pi)*(1/Ixx), Ts);
% ss.pitch = makeADRC_D_ss(4,  4,  (180/pi)*(1/Iyy), Ts);
% ss.yaw   = makeADRC_D_ss(8,  2,  (180/pi)*(1/Izz), Ts);
% 
% % Continuous-time ADRC
% adrc.z     = makeADRC(7,   3,  1);
% adrc.roll  = makeADRC(15,  2.5,  1/Ixx);
% adrc.pitch = makeADRC(15,  2.5,  1/Iyy);
% adrc.yaw   = makeADRC(5,   8,  1/Izz);

%%
data = readtable('NEW006.csv');
time = (data.us - data.us(1)) / 1e6;

pitch = data.pitch_deg;
% curr = data.esc_current_A;
pitch_req = data.pitch_req_Nm;
pitch_alloc = data.pitch_alloc_Nm;
pitch_target = data.pitch_target_deg;

simin_pitch = timeseries(pitch_target, time);

roll = data.roll_deg;
curr = data.esc_current_A;
roll_req = data.roll_req_Nm;
roll_alloc = data.roll_alloc_Nm;
roll_target = data.roll_target_deg;

simin = timeseries(roll_target, time);

%%
% figure
% plot(time, roll)
% yyaxis left
% hold on
% plot(time, roll_target)
% hold on
% plot(out.roll_sim)

figure
plot(time, pitch)
yyaxis left
hold on
plot(time, pitch_target)
hold on
plot(out.pitch_sim)

%%
max_rad_s = 25000 * 2 * pi / 60;
max_rad_s_2 = max_rad_s ^ 2;

% max_thrust = max_rad_s_2 * kf / 9.81

%%




% zCL_h = exp(-omegaCL_h*Ts_h); zESO = exp(-kESO_h*omegaCL_h*Ts_h);
% K_h = [(1-zCL_h)^2/Ts_h^2, (4-(1+zCL_h)^2)/(2*Ts_h)];
% L_h = [(1-zESO^3); 3/(2*Ts_h)*(1-zESO)^2*(1+zESO); 1/Ts_h^2*(1-zESO)^3];
% 
% % Compute ESO matrix/vector A and b for N = 2, cf. Table A.5.2 on page 198
% A_ESO_h = [1-L_h(1), Ts_h-L_h(1)*Ts_h, 1/2*Ts_h^2-1/2*L_h(1)*Ts_h^2; ...
% -L_h(2), 1-L_h(2)*Ts_h, Ts_h-1/2*L_h(2)*Ts_h^2; ...
% -L_h(3), -L_h(3)*Ts_h, 1-1/2*L_h(3)*Ts_h^2];
% 
% B_ESO_h = [1/2*b0_h*Ts_h^2 - 1/2*L_h(1)*b0_h*Ts_h^2; ...
% b0_h*Ts_h-1/2*L_h(2)*b0_h*Ts_h^2; ...
% -1/2*L_h(3)*b0_h*Ts_h^2];

%%


