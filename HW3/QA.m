clear; clc; close all;

fun = @(X) sum(arrayfun(@(i) 7 * i * cos((X(i) - 0.3 * i) ^ 2) ^ 2 + (X(i) - 0.6 * i) ^ 4 + exp(-i * X(i) ^ 2), 1:5));

start_points = {
                ones(1, 5);
                [-5, 6, -2, 8, -9];
                10 * ones(1, 5)
                };

algorithms = {'BFGS (Quasi-Newton)', 'Steepest Descent'};

for alg_idx = 1:length(algorithms)
    current_alg_name = algorithms{alg_idx};

    for sp_idx = 1:length(start_points)
        x0 = start_points{sp_idx};

        options = optimoptions('fminunc', ...
            'Display', 'off', ... % We will print a custom summary
            'PlotFcn', 'optimplotfval', ...
            'FunctionTolerance', 1e-9, ...
            'StepTolerance', 1e-9);

        % Set the specific algorithm
        if strcmp(current_alg_name, 'BFGS (Quasi-Newton)')
            options = optimoptions(options, 'Algorithm', 'quasi-newton');
            % Default HessUpdate for 'quasi-newton' is 'bfgs'
        elseif strcmp(current_alg_name, 'Steepest Descent')
            options = optimoptions(options, ...
                'Algorithm', 'quasi-newton', ...
                'HessUpdate', 'steepdesc');
        end

        tic;
        [x_min, f_min, exitflag, output] = fminunc(fun, x0, options);
        elapsed_time = toc;

        title_str = sprintf('Algorithm: %s\nStart Point: [%s]', ...
            current_alg_name, num2str(x0));
        title(title_str);
        xlabel('Iteration');
        ylabel('Function Value: f(X)');
        grid on;

        clean_alg_name = strrep(current_alg_name, ' ', '_');
        clean_alg_name = strrep(clean_alg_name, '(', '');
        clean_alg_name = strrep(clean_alg_name, ')', '');
        filename = sprintf('matlab_%s_StartPoint_%d.png', clean_alg_name, sp_idx);
        saveas(gcf, filename);

        fprintf('Algorithm: %s\n', current_alg_name);
        fprintf('Starting Point: [%s]\n', num2str(x0));

        fprintf('Found Minimum Point (X_min):\n');
        disp(x_min);
        fprintf('Function Value at Minimum (f_min): %.6f\n\n', f_min);

        fprintf('Algorithm Statistics:\n');
        fprintf(' - Iterations: %d\n', output.iterations);
        fprintf(' - Function Evaluations: %d\n', output.funcCount);
        fprintf(' - Elapsed Time: %.4f seconds\n\n', elapsed_time);

        fprintf('Termination Condition:\n');
        fprintf(' - Exit Flag: %d\n', exitflag);
        fprintf(' - Reason: %s\n\n', get_exit_message(exitflag));

    end

end

function msg = get_exit_message(flag)

    switch flag
        case 1
            msg = 'First-order optimality measure was less than FunctionTolerance, and maximum constraint violation was less than ConstraintTolerance.';
        case 2
            msg = 'Change in x was less than StepTolerance.';
        case 0
            msg = 'Number of iterations exceeded MaxIterations or number of function evaluations exceeded MaxFunctionEvaluations.';
        case -1
            msg = 'Algorithm was terminated by the output function or plot function.';
        case -2
            msg = 'No feasible point was found.';
        case -3
            msg = 'The problem appears to be unbounded.';
        otherwise
            msg = 'Unknown exit flag.';
    end

end

% Algorithm: BFGS (Quasi-Newton)
% Starting Point: [1  1  1  1  1]
% Found Minimum Point (X_min):
%     1.5199    1.8472    2.1526    2.4533    2.7535

% Function Value at Minimum (f_min): 1.062072

% Algorithm Statistics:
%  - Iterations: 16
%  - Function Evaluations: 192
%  - Elapsed Time: 8.6577 seconds

% Termination Condition:
%  - Exit Flag: 1
%  - Reason: First-order optimality measure was less than FunctionTolerance, and maximum constraint violation was less than ConstraintTolerance.

% Algorithm: BFGS (Quasi-Newton)
% Starting Point: [-5  6 -2  8 -9]
% Found Minimum Point (X_min):
%    -0.8006    1.8471   -0.1975    3.3674    2.7535

% Function Value at Minimum (f_min): 25.810170

% Algorithm Statistics:
%  - Iterations: 27
%  - Function Evaluations: 210
%  - Elapsed Time: 1.0109 seconds

% Termination Condition:
%  - Exit Flag: 1
%  - Reason: First-order optimality measure was less than FunctionTolerance, and maximum constraint violation was less than ConstraintTolerance.

% Algorithm: BFGS (Quasi-Newton)
% Starting Point: [10  10  10  10  10]
% Found Minimum Point (X_min):
%     1.5199    1.8472    2.1526    2.4533    2.7534

% Function Value at Minimum (f_min): 1.062072

% Algorithm Statistics:
%  - Iterations: 29
%  - Function Evaluations: 294
%  - Elapsed Time: 0.8881 seconds

% Termination Condition:
%  - Exit Flag: 1
%  - Reason: First-order optimality measure was less than FunctionTolerance, and maximum constraint violation was less than ConstraintTolerance.

% Algorithm: Steepest Descent
% Starting Point: [1  1  1  1  1]
% Found Minimum Point (X_min):
%     1.5183    1.8472    2.1526    2.4533    2.7538

% Function Value at Minimum (f_min): 1.062213

% Algorithm Statistics:
%  - Iterations: 18
%  - Function Evaluations: 504
%  - Elapsed Time: 0.5874 seconds

% Termination Condition:
%  - Exit Flag: 0
%  - Reason: Number of iterations exceeded MaxIterations or number of function evaluations exceeded MaxFunctionEvaluations.

% Algorithm: Steepest Descent
% Starting Point: [-5  6 -2  8 -9]
% Found Minimum Point (X_min):
%     1.5198    1.8472    2.1526    0.1456    2.7534

% Function Value at Minimum (f_min): 33.307812

% Algorithm Statistics:
%  - Iterations: 19
%  - Function Evaluations: 504
%  - Elapsed Time: 0.8890 seconds

% Termination Condition:
%  - Exit Flag: 0
%  - Reason: Number of iterations exceeded MaxIterations or number of function evaluations exceeded MaxFunctionEvaluations.

% Algorithm: Steepest Descent
% Starting Point: [10  10  10  10  10]
% Found Minimum Point (X_min):
%    -0.2752    0.3772    2.1345    3.3674    4.8053

% Function Value at Minimum (f_min): 34.687027

% Algorithm Statistics:
%  - Iterations: 16
%  - Function Evaluations: 504
%  - Elapsed Time: 0.5410 seconds

% Termination Condition:
%  - Exit Flag: 0
%  - Reason: Number of iterations exceeded MaxIterations or number of function evaluations exceeded MaxFunctionEvaluations.
