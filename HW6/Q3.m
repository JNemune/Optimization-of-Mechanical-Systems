clear; clc; close all;

run("Q2.m")
clc; close all;

rng(2);

% Weights
weights = [
           0.1, 0.9;
           0.3, 0.7;
           0.5, 0.5;
           0.6, 0.4
           ];
num_runs = size(weights, 1);
nvars = 5;
lb = [1, 10, 2.5, 80, 100];
ub = [5, 100, 10.5, 100, 150];

% To store results
optimal_points = zeros(num_runs, 2); % To store [T, Z] for each run

% GA Options
options = optimoptions('ga', ...
    'PopulationSize', 100, ...
    'MaxGenerations', 200, ...
    'FunctionTolerance', 1e-4, ...
    'ConstraintTolerance', 1e-3, ...
    'Display', 'off' ...
);

% Run loop
for i = 1:num_runs
    w = weights(i, :);

    % Objective function
    objective_fun = @(x) weighted_sum_obj(x, w);

    % GA(FITNESSFCN,NVARS,A,b,[],[],lb,ub,NONLCON,INTCON,options)
    [x_opt, f_val] = ga(objective_fun, nvars, [], [], [], [], lb, ub, ...
        @heatsink_constraints, 3, options);

    % Get the individual T and Z values for the optimal point
    final_objectives = heatsink_obj(x_opt);
    T_opt = final_objectives(1);
    Z_opt = final_objectives(2);

    % Store and display results for this run
    optimal_points(i, :) = [T_opt, Z_opt];

    fprintf('Weights w1=%.1f, w2=%.1f\n', w(1), w(2));
    fprintf('  - Optimal Weighted Sum (f): %.4f\n', f_val);
    fprintf('  - Corresponding Temp (T):   %.4f °C\n', T_opt);
    fprintf('  - Corresponding Cost (Z):   %.4f\n', Z_opt);
    fprintf('  - Optimal Design [t, L, n, W, Y]:\n');
    fprintf('    t = %.4f mm, L = %.4f mm, n = %d, W = %.4f mm, Y = %.4f mm\n', ...
        x_opt(1), x_opt(2), round(x_opt(3)), x_opt(4), x_opt(5));
end

% Plot
figure;
hold on;
% Plot the original Pareto front from Section 2
plot(f_pareto(:, 1), f_pareto(:, 2), 'bo', 'MarkerSize', 6, 'MarkerFaceColor', 'b', 'DisplayName', 'Pareto Front (Sec 2)');

% Plot the new points found via weighted sum
scatter(optimal_points(:, 1), optimal_points(:, 2), 100, 'r', 'd', 'filled', 'DisplayName', 'Weighted Sum Optima');

% Add labels for each weighted point
for i = 1:num_runs
    label = sprintf(' w=[%.1f, %.1f]', weights(i, 1), weights(i, 2));
    text(optimal_points(i, 1), optimal_points(i, 2), label, 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'right', 'FontSize', 9, 'Color', 'k');
end

title('Weighted Sum Optimal Points on the Pareto Front', 'FontSize', 14);
xlabel('Objective 1: Steady-State Temperature T (°C)', 'FontSize', 12);
ylabel('Objective 2: Total Cost Z', 'FontSize', 12);
legend('Location', 'best');
grid on;
hold off;

function f = weighted_sum_obj(x, w)
    % weighted_sum_obj Calculates a single weighted sum objective.
    %
    %   Input:
    %       x: Design variables [t, L, n, W, Y]
    %       w: Weight vector [w1, w2]
    %
    %   Output:
    %       f: The single combined objective value w1*T + w2*Z

    % Get the original two objectives
    objectives = heatsink_obj(x);
    T = objectives(1);
    Z = objectives(2);

    % Calculate the weighted sum
    f = w(1) * T + w(2) * Z;
end

% Weights w1=0.1, w2=0.9
%   - Optimal Weighted Sum (f): 11.2767
%   - Corresponding Temp (T):   66.7306 °C
%   - Corresponding Cost (Z):   5.1152
%   - Optimal Design [t, L, n, W, Y]:
%     t = 1.2197 mm, L = 14.2637 mm, n = 10, W = 99.9985 mm, Y = 100.0086 mm

% Weights w1=0.3, w2=0.7
%   - Optimal Weighted Sum (f): 21.1623
%   - Corresponding Temp (T):   50.6471 °C
%   - Corresponding Cost (Z):   8.5260
%   - Optimal Design [t, L, n, W, Y]:
%     t = 1.2203 mm, L = 29.7793 mm, n = 10, W = 99.9990 mm, Y = 100.0146 mm

% Weights w1=0.5, w2=0.5
%   - Optimal Weighted Sum (f): 28.7751
%   - Corresponding Temp (T):   45.2294 °C
%   - Corresponding Cost (Z):   12.3208
%   - Optimal Design [t, L, n, W, Y]:
%     t = 1.4208 mm, L = 42.0738 mm, n = 10, W = 99.9984 mm, Y = 116.5012 mm

% Weights w1=0.6, w2=0.4
%   - Optimal Weighted Sum (f): 31.8426
%   - Corresponding Temp (T):   43.0163 °C
%   - Corresponding Cost (Z):   15.0822
%   - Optimal Design [t, L, n, W, Y]:
%     t = 1.6477 mm, L = 48.2275 mm, n = 10, W = 99.9960 mm, Y = 135.1036 mm
