function p = makeADRC_D_firstOrder(wc, kESO, b0, Ts)
%MAKEADRC_D_FIRSTORDER First-order discrete-time LADRC, Tables A.7.1-A.7.2.
% wc is in rad/s, kESO = wo/wc, b0 is the plant gain, Ts is in seconds.
% gamma0 and gamma1 exclude the explicit one-sample delay in C_FBu.

    p.wc = wc;
    p.kESO = kESO;
    p.wo = kESO * wc;
    p.b0 = b0;
    p.Ts = Ts;

    zCL = exp(-wc * Ts);
    zESO = exp(-p.wo * Ts);
    p.zCL = zCL;
    p.zESO = zESO;

    p.k1 = (1 - zCL) / Ts;
    p.k1_over_b0 = p.k1 / b0;

    p.alpha1 = -2 * zESO;
    p.alpha2 = zESO^2;

    scale = 1 / (b0 * Ts);
    p.beta0 = scale * (zCL*zESO^2 - 2*zESO - zCL + 2);
    p.beta1 = scale * (2*zCL*zESO - 2*zCL*zESO^2 + zESO^2 - 1);

    p.gamma0 = zCL*zESO^2 - 2*zESO + 1;
    p.gamma1 = zESO^2 * (1 - zCL);
end
