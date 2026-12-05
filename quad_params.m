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

Trot = 0.06;

% c_float = W/(rho_water*Area);
% z_float = h/2 - c_float;

init_h = 0.03;
end_h = 0.03;

km = 2.3077e-08;
kf = 1.5715e-06;
kf_dshot = 2.0447e-06;

% Max RPM
max_RPM = 138284 / 7;
max_rad_s = max_RPM * 2 * pi / 60;
max_rad_s_2 = max_rad_s ^ 2;

max_thrust = max_rad_s_2 * kf * 4;
max_torque = max_rad_s_2 * km * 4;

%% UASV

W = 2;
Fg = W*g;               % Gravity force

Ixx = 0.0537;
Iyy = 0.02426;
Izz = 0.07008;

inertia_mx = [Ixx; Iyy; Izz;];

% TD parameters

r0_angle = 10;
h0_angle = Ts*10;

r0_h = 1/4;

h0_h = Ts_h;
arm_L = 0.340;

Alloc = [ kf,     kf,     kf,     kf;
          0,  -kf*arm_L,      0,   kf*arm_L;
        -kf*arm_L,      0,   kf*arm_L,      0;
          km,    -km,     km,    -km ];

K_alloc = Alloc \ diag([W, 1, 1, 1]);

% Discrete-time ADRC, wc, kESO, b0
adrcD.z     = makeADRC_D(3,  5,  1,     Ts_h);

adrcD.roll  = makeADRC_D(2.5,  2,  (180/pi)*(1/Ixx), Ts);
adrcD.pitch = makeADRC_D(2,  2,  (180/pi)*(1/Iyy), Ts);
adrcD.yaw   = makeADRC_D(8,  2,  (180/pi)*(1/Izz), Ts);

ss.h     = makeADRC_D_ss(3,  5,  1,     Ts_h);
ss.roll  = makeADRC_D_ss(5,  4,  (180/pi)*(1/Ixx), Ts);
ss.pitch = makeADRC_D_ss(4,  4,  (180/pi)*(1/Iyy), Ts);
ss.yaw   = makeADRC_D_ss(8,  2,  (180/pi)*(1/Izz), Ts);

% adrcD.roll = makeADRC_D_halfGains(5,  2,  (180/pi)*(1/Ixx), Ts);
% adrcD.pitch = makeADRC_D_halfGains(5,  2,  (180/pi)*(1/Ixx), Ts);

% Continuous-time ADRC
adrc.z     = makeADRC(7,   3,  1);
adrc.roll  = makeADRC(15,  2.5,  1/Ixx);
adrc.pitch = makeADRC(15,  2.5,  1/Iyy);
adrc.yaw   = makeADRC(5,   8,  1/Izz);
%% FPV

W = 0.6;
Fg = W*g;               % Gravity force

Ixx = 0.0025;
Iyy = 0.0025;
Izz = 0.0043;

inertia_mx = [Ixx; Iyy; Izz;];

% Max RPM
max_RPM = 138284 / 7;
max_rad_s = max_RPM * 2 * pi / 60;
max_rad_s_2 = max_rad_s ^ 2;

% TD parameters
r0_position = 1;
r0_angle = 1000;
h0 = Ts;
h0_angle = Ts * 10;

r0_h = 1/2;
h0_h = Ts_h;

arm_L = 0.226;

Alloc = [ kf,     kf,     kf,     kf;
          0,  -kf*arm_L,      0,   kf*arm_L;
        -kf*arm_L,      0,   kf*arm_L,      0;
          km,    -km,     km,    -km ];

K_alloc = Alloc \ diag([W, 1, 1, 1]);

% Discrete-time ADRC, wc, kESO, b0
adrcD.z     =   makeADRC_D(7,  2.5,  1,     Ts_h);
adrcD.roll     = makeADRC_D(7,  3,  (180/pi)*(1/Ixx), Ts);
adrcD.pitch    = makeADRC_D(7,  3,  (180/pi)*(1/Iyy), Ts);

adrcD.yaw      = makeADRC_D(1,  4,     (180/pi)*(1/Izz),  Ts);

adrcD.yawRate  = makeADRC_D_firstOrder(5,  3, (180/pi)*(1/Izz),  Ts);

% Continuous-time ADRC
adrc.z     = makeADRC(7,   3,  1);
adrc.roll  = makeADRC(15,  2.5,  1/Ixx);
adrc.pitch = makeADRC(15,  2.5,  1/Iyy);
adrc.yaw   = makeADRC(5,   8,  1/Izz);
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


