function [xmin, fmin, iterations] = powell(func, x0, tol_x, tol_fun)
    % POWELL Minimizes a function using Powell's Conjugate Direction Method.
    %
    %   [xmin, fmin, iterations] = powell_optimizer(func, x0, options)
    %
    %   Inputs:
    %       func        - A handle to the function to be minimized.
    %       x0          - The starting point (column vector).
    %       tol_x       - Tolerance on the solution point x.
    %       tol_fun     - Tolerance on the function value.
    %       max_iter    - Maximum number of iterations.
    %
    %   Outputs:
    %       xmin       - The point at which the minimum is found.
    %       fmin       - The minimum value of the function.
    %       iterations - The number of iterations performed.

    n = length(x0);
    p = x0;
    f_p = func(p);

    directions = eye(n);
    iterations = 0;

    while true
        iterations = iterations + 1;
        p0 = p;
        f0 = f_p;
        delta_f_max = -1;
        idx_max = -1;
        fprintf("Iter: %d\n", iterations);

        % Line Search Along Each Direction
        for i = 1:n
            direction_i = directions(:, i);

            line_search_func = @(alpha) func(p + alpha * direction_i);
            opts = optimoptions('fminunc', ...
                'Algorithm', 'quasi-newton', ...
                'Display', 'off', ...
                'FiniteDifferenceType', 'central', ...
                'OptimalityTolerance', tol_fun, ...
                'StepTolerance', tol_x ...
            );
            [alpha_min, ~] = fminunc(line_search_func, 0, opts);

            % Keep track of the largest function decrease
            f_old = f_p;
            p = p + alpha_min * direction_i;
            f_p = func(p);

            if (f_old - f_p) > delta_f_max
                delta_f_max = f_old - f_p;
                idx_max = i;
            end

            fprintf("\toptimize in direction: [%f, %f, %f, %f]\n", direction_i);
            fprintf("\t\talpha: %f\n", alpha_min);
            fprintf("\t\tpoint: [%f, %f, %f, %f]\n", p);
            fprintf("\t\tf(point): %f\n", f_p);
            fprintf("\t\tdelta_f: %f\n", f_old - f_p);
            fprintf("\t\tidx_max: %d\n", idx_max);
            fprintf("\t\tdelta_f_max: %f\n", delta_f_max);

        end

        % Update Direction Set
        pattern_direction = p - p0;
        f_pattern_end = func(p + pattern_direction);
        fprintf("\toptimize in pattern direction: [%f, %f, %f, %f]\n", pattern_direction);
        fprintf("\t\tpoint: [%f, %f, %f, %f]\n", p + pattern_direction);
        fprintf("\t\tf(point): %f\n", f_pattern_end);
        fprintf("\t\tf0: %f\n", f0);

        % Check if a new conjugate direction should be added
        if f_pattern_end < f0
            % linearly dependancy
            % 2 * (f0 - 2 * f_p + f_pattern_end) * (f0 - f_p - delta_f_max) ^ 2 < delta_f_max * (f0 - f_pattern_end) ^ 2
            fprintf("\tpattern search? YES\n");

            % Minimize along the pattern direction
            line_search_func = @(alpha) func(p + alpha * pattern_direction);
            opts = optimoptions('fminunc', ...
                'Algorithm', 'quasi-newton', ...
                'Display', 'off', ...
                'FiniteDifferenceType', 'central', ...
                'OptimalityTolerance', tol_fun, ...
                'StepTolerance', tol_x ...
            );
            [alpha_min, ~] = fminunc(line_search_func, 0, opts);

            p = p + alpha_min * pattern_direction;
            f_p = func(p);

            % Replace the direction of largest decrease with the pattern direction
            directions(:, idx_max) = pattern_direction;
            fprintf("\t\talpha: %f\n", alpha_min);
            fprintf("\t\tpoint: [%f, %f, %f, %f]\n", p);
            fprintf("\t\tf(point): %f\n", f_p);
            fprintf("\t\tdirections:\n");

            for i = 1:n
                fprintf("\t\t\t[%f, %f, %f, %f]\n", directions(:, i));
            end

        else
            fprintf("\tPattern search: NO\n");
            fprintf("\t\tdirections:\n");

            for i = 1:n
                fprintf("\t\t\t[%f, %f, %f, %f]\n", directions(:, i));
            end

        end

        % Check for Convergence
        % relative convergence
        % 2 * (f0 - f_p) <= tol_fun * (abs(f0) + abs(f_p))
        fprintf("\tf0 - f: %f\n", abs(f0 - f_p));
        fprintf("\tx0 - x: %f\n", norm(p - p0));

        if abs(f0 - f_p) < tol_fun || norm(p - p0) < tol_x
            break;
        end

    end

    xmin = p;
    fmin = f_p;
end
