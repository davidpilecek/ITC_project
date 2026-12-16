%% PID and ADRC tracking errors
% Keep this script beside the MAT files. Each file contains one timeseries.

clc;clear;close all
logFolder = 'C:\Users\David\Documents\MATLAB\S5\ITC_project';
kf = 1.5715e-6;   % N/(rad/s)^2, from quad_params.m

% Each test has its own time vector. Inspect e.g. height.PID_error to debug.
height  = trackingData(logFolder, "h");
roll    = trackingData(logFolder, "roll");
pitch   = trackingData(logFolder, "pitch");
yawRate = trackingData(logFolder, "yawrate");

figure
plot(height.PID)
hold on
plot(height.ADRC)

figure
plot(roll.PID)
hold on
plot(roll.ADRC)

figure
plot(pitch.PID)
hold on
plot(pitch.ADRC)


%% Tracking metrics over the full duration of each test
% RMSE and peak have the signal's units. IAE also includes seconds.
metrics.tracking = [errorMetrics(height,  "Height (m)");
                    errorMetrics(roll,    "Roll (deg)");
                    errorMetrics(pitch,   "Pitch (deg)");
                    errorMetrics(yawRate, "Yaw rate (deg/s)")];
disp(metrics.tracking)

%% Collective thrust during the height test
pidThrust  = collectiveThrust(logFolder, "pid_u", kf);
adrcThrust = collectiveThrust(logFolder, "adrc_u", kf);

metrics.effort = [thrustMetrics(pidThrust,  "PID");
                  thrustMetrics(adrcThrust, "ADRC")];
disp(metrics.effort)

%% Local functions
function data = trackingData(folder, axisName)
    pid  = readLog(folder, "pid_"  + axisName);
    adrc = readLog(folder, "adrc_" + axisName);
    ref  = readLog(folder, "ref_"  + axisName);

    % PID and ADRC share sample times within each axis. The reference
    % has extra solver samples. Read the command in effect at each output.
    t = pid.Time(:);
    reference = interp1(ref.Time(:), double(ref.Data(:)), t, 'previous');
    data = table(t, reference, double(pid.Data(:)), double(adrc.Data(:)), ...
        'VariableNames', {'Time','Reference','PID','ADRC'});

    data.PID_error  = data.Reference - data.PID;
    data.ADRC_error = data.Reference - data.ADRC;
end

function result = errorMetrics(data, signal)
    % One column per controller. Reduce each column independently.
    e = [data.PID_error, data.ADRC_error];
    RMSE = sqrt(mean(e.^2, 1));
    peak = max(abs(e), [], 1);
    IAE  = trapz(data.Time, abs(e), 1);

    result = table([signal; signal], ["PID"; "ADRC"], RMSE', peak', IAE', ...
        'VariableNames', {'Signal','Controller','RMSE','MaxAbsError','IAE'});
end

function thrust = collectiveThrust(folder, name, kf)
    % Motor commands are already squared speeds. Put each motor in a column.
    u = readLog(folder, name);
    omegaSquared = double(squeeze(u.Data));
    if ~u.IsTimeFirst
        omegaSquared = omegaSquared.';
    end
    force = kf * sum(omegaSquared, 2);
    thrust = table(u.Time(:), force, 'VariableNames', {'Time','Force_N'});
end

function result = thrustMetrics(thrust, controller)
    % Each command lasts until the next sample. Weight by that duration
    % because the two thrust logs have different solver time steps.
    dt = diff(thrust.Time);
    F = thrust.Force_N;
    rmsForce = sqrt(sum(F(1:end-1).^2 .* dt) / sum(dt));
    totalVariation = sum(abs(diff(F)));

    result = table(controller, rmsForce, totalVariation, ...
        'VariableNames', {'Controller','RMS_N','TotalVariation_N'});
end

function signal = readLog(folder, name)
    % Loading into a struct keeps the logged data separate from PID gains.
    file = load(fullfile(folder, name + ".mat"));
    signal = file.ans;
end
