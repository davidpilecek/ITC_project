function p = makeADRC_D_ss(omegaCL, kESO, b0, Ts)

    p.wc   = omegaCL;
    p.kESO = kESO;
    p.wo   = kESO * omegaCL;
    p.b0   = b0;
    p.Ts   = Ts;

    zCL  = exp(-p.wc * Ts);
    zESO = exp(-p.wo * Ts);

    p.zCL  = zCL;
    p.zESO = zESO;

    p.K = [(1 - zCL)^2 / Ts^2, ...
           (1 - zCL) * (3 + zCL) / (2 * Ts)];

    p.L = [1 - zESO^3;
           3 * (1 - zESO)^2 * (1 + zESO) / (2 * Ts);
           (1 - zESO)^3 / Ts^2];

    % ZOH model with states [output; output rate; total disturbance]
    Ad = [1, Ts, Ts^2/2;
          0,  1, Ts;
          0,  0, 1];

    Bd = b0 * [Ts^2/2; Ts; 0];
    C  = [1, 0, 0];

    correction = eye(3) - p.L * C;
    p.A_ESO = correction * Ad;
    p.B_ESO = correction * Bd;
end