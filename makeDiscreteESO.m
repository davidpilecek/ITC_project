function [Aeso, beso, l, Ad, bd, C] = makeDiscreteESO(order, b0, wo, Ts)
    % order = 1 for y_dot = b0*u + f
    % order = 2 for y_ddot = b0*u + f
    % wo is the observer bandwidth in rad/s, Ts is in seconds.
    assert(ismember(order, [1 2]), 'Use plant order 1 or 2.');

    n = order + 1;                 % Includes the disturbance state
    A = diag(ones(n-1, 1), 1);
    b = zeros(n, 1);
    b(order) = b0;
    C = [1, zeros(1, n-1)];

    % Exact ZOH discretization of the augmented plant
    plantD = c2d(ss(A, b, C, 0), Ts, 'zoh');
    Ad = plantD.A;
    bd = plantD.B;

    % Current-observer gain for repeated poles at p = exp(-wo*Ts)
    q = -expm1(-wo*Ts);            % Numerically accurate 1 - p
    switch order
        case 1
            l = [q*(2-q);
                 q^2/Ts];
        case 2
            l = [q*(3 - 3*q + q^2);
                 1.5*q^2*(2-q)/Ts;
                 q^3/Ts^2];
    end

    Aeso = (eye(n) - l*C)*Ad;
    beso = (eye(n) - l*C)*bd;
end