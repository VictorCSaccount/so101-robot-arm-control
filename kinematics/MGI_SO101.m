function [q1, q2, q3, q4, q5] = MGI_SO101(Px, Py, Pz, phi, psi)
    % MGI cu alegerea ramurii de cot SI a orientarii (phi).
    % Daca phi cerut nu permite punctul, se cauta cea mai apropiata
    % orientare care are solutie in limite, ca sa se poata ajunge in
    % orice punct accesibil al bratului.
    persistent P_pos P_vel q_prev
    if isempty(P_vel), P_vel = zeros(5, 1); end
    if isempty(q_prev), q_prev = zeros(5, 1); end

    L0 = 0.0388; L1 = 0.0624; L2 = 0.0304; L3 = 0.0542;
    L4 = 0.1126; L5 = 0.0280; L6 = 0.1349; L7 = 0.0611;
    L8 = 0.0075; L9 = 0.0950;
    Lw  = L7 + L9 + 0.004;
    L8e = L8 - 0.0244;

    q_min = [-2.1077; -1.8408; -1.4941; -1.5417; -2.8026];
    q_max = [ 1.8776;  1.6644;  1.7365;  1.9021;  2.8916];

    dt = 0.15;

    % cadru lume (X inainte, Y stanga, Z sus) -> cadru MGD
    Px_m = -Py;  Py_m =  Px;  Pz_m =  Pz;
    if isempty(P_pos), P_pos = [Px_m; Py_m; Pz_m; phi; psi]; end
    P_tinta = [Px_m; Py_m; Pz_m; phi; psi];

    %% S-curve
    wn = 4.5; zeta = 1.0;
    max_vel_xyz = 0.50; max_vel_ang = 2.00;
    P_acc = wn^2*(P_tinta - P_pos) - 2*zeta*wn*P_vel;
    P_vel = P_vel + P_acc*dt;
    v_norm = norm(P_vel(1:3));
    if v_norm > max_vel_xyz
        P_vel(1:3) = P_vel(1:3)*(max_vel_xyz/v_norm);
    end
    P_vel(4:5) = max(-max_vel_ang, min(max_vel_ang, P_vel(4:5)));
    P_pos = P_pos + P_vel*dt;

    Px_c = P_pos(1); Py_c = P_pos(2); Pz_c = P_pos(3);
    phi_c = P_pos(4); psi_c = P_pos(5);

    a2 = hypot(L4,L5); a3 = L6;
    beta = atan2(L4,L5);
    q1_base = atan2(-Px_c, Py_c - L0);

    %% cautare orientare: intai phi cerut, apoi cea mai apropiata
    dphis = [0 0.10 -0.10 0.20 -0.20 0.35 -0.35 0.50 -0.50 ...
             0.70 -0.70 0.90 -0.90 1.20 -1.20 1.50 -1.50];

    q_nou = q_prev;
    gasit = false;

    for it = 1:numel(dphis)
        ph = phi_c + dphis(it);
        s1 = sin(q1_base); c1 = cos(q1_base);
        cf = cos(ph); sf = sin(ph);
        y_ef = [-s1*cf; c1*cf; sf];
        z_ef = [ s1*sf; -c1*sf; cf];
        P4 = [Px_c; Py_c; Pz_c] - Lw*y_ef + L8e*z_ef;
        q1t = atan2(-P4(1), P4(2) - L0);
        r4 = max(hypot(P4(1), P4(2)-L0) - L2, 0.01);
        h4 = P4(3) - (L1+L3);
        c3 = (r4^2 + h4^2 - a2^2 - a3^2)/(2*a2*a3);
        if abs(c3) > 1
            continue;
        end
        g  = atan2(h4, r4);
        q1c = q_prev(1) + atan2(sin(q1t - q_prev(1)), cos(q1t - q_prev(1)));

        cand = zeros(5,2);
        for kk = 1:2
            s3 = (2*kk-3)*sqrt(max(0,1-c3^2));
            th3 = atan2(s3, c3);
            q3c = th3 + beta;
            q2c = g - atan2(a3*s3, a2 + a3*c3) - beta;
            q4c = ph - q2c - q3c;
            cand(:,kk) = [q1c; q2c; q3c; q4c; psi_c];
        end

        inlim = all(cand >= q_min & cand <= q_max, 1);
        if any(inlim)
            d2 = sum((cand - q_prev).^2, 1);
            d2(~inlim) = inf;
            [~, kb] = min(d2);
            q_nou = cand(:,kb);
            gasit = true;
            break;
        end
    end

    if ~gasit
        %% nici o orientare nu merge: cel mai apropiat punct (clamp)
        ph = phi_c;
        s1 = sin(q1_base); c1 = cos(q1_base);
        cf = cos(ph); sf = sin(ph);
        y_ef = [-s1*cf; c1*cf; sf];
        z_ef = [ s1*sf; -c1*sf; cf];
        P4 = [Px_c; Py_c; Pz_c] - Lw*y_ef + L8e*z_ef;
        r4 = max(hypot(P4(1), P4(2)-L0) - L2, 0.01);
        h4 = P4(3) - (L1+L3);
        c3 = max(-1, min(1, (r4^2 + h4^2 - a2^2 - a3^2)/(2*a2*a3)));
        g  = atan2(h4, r4);
        q1c = q_prev(1) + atan2(sin(q1_base - q_prev(1)), cos(q1_base - q_prev(1)));
        cand = zeros(5,2);
        for kk = 1:2
            s3 = (2*kk-3)*sqrt(max(0,1-c3^2));
            th3 = atan2(s3, c3);
            q3c = th3 + beta;
            q2c = g - atan2(a3*s3, a2 + a3*c3) - beta;
            q4c = ph - q2c - q3c;
            cand(:,kk) = [q1c; q2c; q3c; q4c; psi_c];
        end
        cand = max(q_min, min(q_max, cand));
        d2 = sum((cand - q_prev).^2, 1);
        [~, kb] = min(d2);
        q_nou = cand(:,kb);
    end

    q_nou = max(q_min, min(q_max, q_nou));
    q_prev = q_nou;

    % cadru MGD -> sensul actionarilor
    q_out = -q_nou;

    q1 = double(q_out(1)); q2 = double(q_out(2)); q3 = double(q_out(3));
    q4 = double(q_out(4)); q5 = double(q_out(5));
end
