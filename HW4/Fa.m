function J_penalized = Fa(params)
    global fa_iter
    persistent y_d t_vec s

    if isempty(s)
        s = tf('s');
        t_final = 3;
        tr_d = 0.15;
        Mp_d = 0.25/2;
        omega_n_d = 1.8 / tr_d;
        zeta_d = -log(Mp_d) / sqrt(pi ^ 2 + log(Mp_d) ^ 2);
        G_desired = omega_n_d ^ 2 / (s ^ 2 + 2 * zeta_d * omega_n_d * s + omega_n_d ^ 2);
        [y_d, t_vec] = step(G_desired, t_final);
    end

    kp = params(1);
    ki = params(2);
    kd = params(3);
    N = params(4);
    k = 0.25;
    tau_nodes = linspace(1, 2, 21);

    function error_integral = inner_integral(tau)
        G_plant = k / (tau * s + 1);
        G_pid = kp + ki / s + kd * s / (s + N);
        G_closed_loop = feedback(G_pid * G_plant, 1);
        y_actual = step(G_closed_loop, t_vec);

        % Calculate squared error and integrate over time
        squared_error = (y_d - y_actual) .^ 2;
        error_integral = trapz(t_vec, squared_error);
    end

    err_tau = arrayfun(@inner_integral, tau_nodes);
    J = trapz(tau_nodes, err_tau);

    % interior penalty
    r = 1e-3;
    penalty = 0;

    % positive params
    if any(params <= 0)
        penalty = inf;
    else
        penalty = penalty - r * sum(1 ./ -params);
    end

    tau = 1.5;
    Gp = k / (tau * s + 1);
    Gc = kp + ki / s + kd * s / (s + N);
    Gcl = feedback(Gc * Gp, 1);

    % non-minimum: zeros
    zsys = zero(Gcl);

    if any(real(zsys) >= 0)
        penalty = inf;
    else
        penalty = penalty - r * sum(1 ./ real(zsys));
    end

    % overshoot
    si = stepinfo(Gcl);
    Mp_val = si.Overshoot / 100;

    if Mp_val >= 0.25
        penalty = inf;
    else
        penalty = penalty - r * (1 / (Mp_val - 0.25));
    end

    % rise time
    % if si.RiseTime > 0.15
    %     penalty = inf;
    % else
    %     penalty = penalty - r * (1 / (si.RiseTime - .15));
    % end

    % stability: poles
    psys = pole(Gcl);

    if any(real(psys) >= 0)
        penalty = inf;
    else
        penalty = penalty - r * sum(1 ./ real(psys));
    end

    % actuator saturation
    Usys = feedback(Gc, Gp);
    u_t = step(Usys, t_vec);
    max_u = max(abs(u_t));

    if max_u >= 100
        penalty = inf;
    else
        penalty = penalty - r * (1 / (max_u - 100));
    end

    fa_iter = fa_iter + 1;
    J_penalized = J + penalty;
end
