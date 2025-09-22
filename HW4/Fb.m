function J_penalized = Fb(params)
    global fb_iter;

    s = tf('s');
    tr_d = 0.15; % Desired rise time
    k = 0.25; % System gain
    tau_min = 1; % Minimum time constant
    tau_max = 2; % Maximum time constant

    % Create a vector of tau values for numerical integration
    tau_nodes = linspace(tau_min, tau_max, 21);

    % Unpack design variables
    kp = params(1);
    ki = params(2);
    kd = params(3);
    N = params(4);

    % --- Objective Function Calculation ---
    % This inner function calculates the squared rise time error for a single tau
    function rise_time_error_sq = inner_function(tau)
        % Define the plant and controller for the given tau
        G_plant = k / (tau * s + 1);
        G_pid = kp + ki / s + kd * s / (s + N);
        G_closed_loop = feedback(G_pid * G_plant, 1);

        % Check for stability before calculating stepinfo to avoid errors
        if ~isstable(G_closed_loop)
            tr_actual = inf; % Assign a large rise time if unstable
        else
            % Calculate step response characteristics
            sys_info = stepinfo(G_closed_loop);
            tr_actual = sys_info.RiseTime;
        end

        % Calculate the squared error
        rise_time_error_sq = (tr_d - tr_actual) ^ 2;
    end

    % Calculate the squared error for each tau value
    tr_errors_sq = arrayfun(@inner_function, tau_nodes);

    % Integrate the squared error over the range of tau using the trapezoidal rule
    J = trapz(tau_nodes, tr_errors_sq);

    % --- Interior Penalty Function ---
    % The penalty function ensures that the constraints are met.
    r = 1e-3; % Penalty parameter (can be tuned)
    penalty = 0;

    % Constraint 1: All parameters must be positive
    if any(params <= 0) % Use a small epsilon to avoid division by zero
        penalty = inf; % Assign infinite penalty for invalid parameters
    else
        penalty = penalty - r * sum(1 ./ -params);
    end

    % For the remaining constraints, we check them at the nominal tau = 1.5
    % This is a simplification but common in robust design. A more rigorous
    % approach would check them across the entire tau range.
    tau = 1.5;
    Gp = k / (tau * s + 1);
    Gc = kp + ki / s + kd * s / (s + N);
    Gcl = feedback(Gc * Gp, 1);

    % Constraint 3: Non-minimum phase (zeros must have negative real parts) -> No Undershoot
    zsys = zero(Gcl);
    % Only penalize if there are zeros to check
    if any(real(zsys) >= 0)
        penalty = inf;
    else
        penalty = penalty - r * sum(1 ./ real(zsys));
    end

    % Constraint 4: Overshoot <= 25%
    si = stepinfo(Gcl);
    Mp_val = si.Overshoot / 100;

    if Mp_val >= 0.25
        penalty = inf;
    else
        penalty = penalty - r * (1 / (Mp_val - 0.25));
    end

    % Constraint 2: Stability (poles must have negative real parts)
    psys = pole(Gcl);

    if any(real(psys) >= 0)
        penalty = inf;
    else
        penalty = penalty - r * sum(1 ./ real(psys));
    end

    % Constraint 5: Actuator Saturation |u(t)| <= 100
    Usys = feedback(Gc, Gp);
    [u_t, ~] = step(Usys, 3); % Simulate for 3 seconds
    max_u = max(abs(u_t));

    if max_u >= 100
        penalty = inf;
    else
        penalty = penalty - r * (1 / (max_u - 100));
    end

    % Increment the function evaluation counter
    fb_iter = fb_iter + 1;

    % Final penalized objective function value
    J_penalized = J + penalty;
end
