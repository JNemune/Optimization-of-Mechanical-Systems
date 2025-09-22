clear; clc; close all;
rng(2);

nvars = 5; % Number of design variables: [t, L, n, W, Y]

% Bounds for the variables [t, L, n, W, Y] in mm
lb = [1, 10, 2.5, 80, 100]; % Lower bounds
ub = [5, 100, 10.5, 100, 150]; % Upper bounds

% Set options for the solver
options = optimoptions('gamultiobj', ...
    'PopulationSize', 200, ...
    'MaxGenerations', 300, ...
    'PlotFcn', 'gaplotpareto', ... % Visualize the Pareto front during optimization
    'FunctionTolerance', 1e-4, ...
    'ConstraintTolerance', 1e-3);

% Run the solver
% GAMULTIOBJ(FITNESSFCN,NVARS,A,b,Aeq,beq,lb,ub,NONLCON,intcon,options)
[x_pareto, f_pareto, exitflag, output] = gamultiobj(@heatsink_obj, nvars, ...
    [], [], [], [], lb, ub, @heatsink_constraints, 3, options);

% Utopia Point
utopia_point = [min(f_pareto(:, 1)), min(f_pareto(:, 2))];

% Knee Point
% Normalize the Pareto front data to a [0, 1]
f_pareto_norm = (f_pareto - min(f_pareto)) ./ (max(f_pareto) - min(f_pareto));
utopia_norm = [0, 0];
distances = sqrt(sum((f_pareto_norm - utopia_norm) .^ 2, 2));
[~, knee_idx] = min(distances);
knee_point_objectives = f_pareto(knee_idx, :);
knee_point_vars = x_pareto(knee_idx, :);

fprintf('Utopia Point:\n');
fprintf('  - Temperature (T): %.4f °C\n', utopia_point(1));
fprintf('  - Cost (Z):          %.4f\n\n', utopia_point(2));

fprintf('Knee Point:\n');
fprintf('  - Temperature (T): %.4f °C\n', knee_point_objectives(1));
fprintf('  - Cost (Z):          %.4f\n', knee_point_objectives(2));
fprintf('  - Corresponding Design Variables [t, L, n, W, Y]:\n');
fprintf('    t = %.4f mm, L = %.4f mm, n = %.0f, W = %.4f mm, Y = %.4f mm\n', ...
    knee_point_vars(1), knee_point_vars(2), round(knee_point_vars(3)), ...
    knee_point_vars(4), knee_point_vars(5));

figure;
plot(f_pareto(:, 1), f_pareto(:, 2), 'bo', 'MarkerFaceColor', 'b');
grid on;
title('Pareto Front: Temperature vs. Cost', 'FontSize', 14);
xlabel('Objective 1: Steady-State Temperature T (°C)', 'FontSize', 12);
ylabel('Objective 2: Total Cost Z', 'FontSize', 12);
legend('Pareto Optimal Solutions', 'Location', 'best');

hold on;
plot(utopia_point(1), utopia_point(2), 'rs', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
plot(knee_point_objectives(1), knee_point_objectives(2), 'gd', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
legend('Pareto Optimal Solutions', 'Utopia Point', 'Knee Point (Compromise)', 'Location', 'best');
hold off;

% Optimization terminated: average change in the spread of Pareto solutions less than options.FunctionTolerance.
% Utopia Point:
%   - Temperature (T): 37.7618 °C
%   - Cost (Z):          4.5374

% Knee Point:
%   - Temperature (T): 48.2678 °C
%   - Cost (Z):          10.7222
%   - Corresponding Design Variables [t, L, n, W, Y]:
%     t = 1.7073 mm, L = 31.9877 mm, n = 10, W = 98.6280 mm, Y = 118.4154 mm
