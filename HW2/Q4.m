clear; clc; close all;

% Define the objective function using an anonymous function
f = @(x) -exp(- ((x(1) - 2) ^ 2 + (x(2) - 3) ^ 2)) -exp(- ((x(1) - 8) ^ 2 + (x(2) - 6) ^ 2)) + 0.422 * x(1) + 0.745 * x(2) - 0.0259 * x(1) * x(2);

% Define the linear inequality constraints (A*x <= b)
% g1: 2*x1 - x2 - 4 >= 0  --> -2*x1 + x2 <= -4
% g2: 2*x1 - 7*x2 + 10 <= 0
A = [-2, 1;
     2, -7];
b = [-4;
     -10];

% No linear equality constraints
Aeq = [];
beq = [];

% No lower or upper bounds
lb = [];
ub = [];

% Define the nonlinear constraints (c(x) <= 0)
% g3: x2^2 + (x1 - 2)^2 - 100 <= 0
nonlcon = @(x)deal((x(1) - 2) ^ 2 + x(2) ^ 2 - 100, []); % c(x), ceq(x)

% Specify the 'interior-point' algorithm and display iterative output
options = optimoptions('fmincon', 'Algorithm', 'interior-point', 'Display', 'iter-detailed', 'EnableFeasibilityMode', true);

% Define three different starting points for the solver
initial_points = [2, 2; % A point close to one of the function's valleys
                  8, 8; % A point near the other valley
                  5, 5]; % A central point in the feasible region

% Preallocate a table to store the results
num_points = size(initial_points, 1);
results = table('Size', [num_points, 5], ...
    'VariableTypes', {'string', 'string', 'double', 'double', 'string'}, ...
    'VariableNames', {'InitialPoint', 'OptimalPoint', 'FunctionValue', 'FuncEvaluations', 'ActiveConstraints'});

for i = 1:num_points
    x0 = initial_points(i, :);
    fprintf('----- Running Optimization from Initial Point: [%.2f, %.2f] -----\n', x0(1), x0(2));

    % Run the fmincon solver
    [x_opt, fval, exitflag, output] = fmincon(f, x0, A, b, Aeq, beq, lb, ub, nonlcon, options);

    % Store the results
    results.InitialPoint(i) = sprintf('[%.2f, %.2f]', x0(1), x0(2));
    results.OptimalPoint(i) = sprintf('[%.4f, %.4f]', x_opt(1), x_opt(2));
    results.FunctionValue(i) = fval;
    results.FuncEvaluations(i) = output.funcCount;

    % Check for active constraints at the solution
    active_constraints = '';
    tol = 1e-5; % Tolerance for checking if a constraint is active

    if abs(-2 * x_opt(1) + x_opt(2) + 4) < tol
        active_constraints = [active_constraints, 'g1 '];
    end

    if abs(2 * x_opt(1) - 7 * x_opt(2) + 10) < tol
        active_constraints = [active_constraints, 'g2 '];
    end

    if abs((x_opt(1) - 2) ^ 2 + x_opt(2) ^ 2 - 100) < tol
        active_constraints = [active_constraints, 'g3 '];
    end

    if isempty(active_constraints)
        active_constraints = 'None';
    end

    results.ActiveConstraints(i) = strtrim(active_constraints);

    fprintf('----- Finished Run %d -----\n\n', i);
end

disp(results);

% ----- Running Optimization from Initial Point: [2.00, 2.00] -----
%                                             First-order      Norm of
%  Iter F-count            f(x)  Feasibility   optimality         step
%     0       3    1.862521e+00    2.000e+00    2.081e-01
%     1       7    2.260712e+00    9.603e-01    4.773e-01    6.891e-01
%     2      10    2.870579e+00    0.000e+00    5.505e-01    6.822e-01
%     3      13    2.897136e+00    0.000e+00    9.956e-02    3.059e-02
%     4      16    2.780233e+00    0.000e+00    6.457e-02    1.333e-01
%     5      19    2.755626e+00    0.000e+00    6.203e-02    3.279e-02
%     6      22    2.758810e+00    0.000e+00    2.014e-02    4.030e-03
%     7      25    2.727233e+00    0.000e+00    6.715e-03    3.682e-02
%     8      28    2.726901e+00    0.000e+00    4.000e-03    3.983e-04
%     9      31    2.719009e+00    0.000e+00    7.324e-04    9.248e-03
%    10      34    2.718991e+00    0.000e+00    4.001e-05    2.244e-05
%    11      37    2.718912e+00    0.000e+00    1.648e-05    9.292e-05
%    12      40    2.718912e+00    0.000e+00    4.000e-07    2.655e-09

% Optimization completed: The relative first-order optimality measure, 4.000000e-07,
% is less than options.OptimalityTolerance = 1.000000e-06, and the relative maximum constraint
% violation, 0.000000e+00, is less than options.ConstraintTolerance = 1.000000e-06.

% ----- Finished Run 1 -----

% ----- Running Optimization from Initial Point: [8.00, 8.00] -----
%                                             First-order      Norm of
%  Iter F-count            f(x)  Feasibility   optimality         step
%     0       3    7.660084e+00    0.000e+00    6.045e-01
%     1       6    7.616482e+00    0.000e+00    6.350e-01    1.867e-01
%     2      10    6.252070e+00    0.000e+00    1.105e+00    2.082e+00
%     3      14    5.713888e+00    0.000e+00    3.165e-01    1.567e+00
%     4      17    5.454239e+00    0.000e+00    3.469e-01    5.702e-01
%     5      21    5.259055e+00    0.000e+00    3.961e-01    3.346e-01
%     6      25    5.118860e+00    0.000e+00    4.158e-01    2.336e-01
%     7      28    4.898778e+00    0.000e+00    4.349e-01    4.450e-01
%     8      32    3.969867e+00    0.000e+00    4.830e-01    1.909e+00
%     9      38    3.847302e+00    0.000e+00    4.887e-01    2.433e-01
%    10      43    3.629156e+00    0.000e+00    4.978e-01    4.260e-01
%    11      48    3.459063e+00    0.000e+00    4.569e-01    3.193e-01
%    12      53    3.172875e+00    0.000e+00    3.731e-01    4.786e-01
%    13      56    2.808061e+00    0.000e+00    2.650e-01    4.796e-01
%    14      59    2.929436e+00    0.000e+00    1.284e-01    1.457e-01
%    15      62    2.834022e+00    0.000e+00    1.003e-01    1.151e-01
%    16      65    2.824099e+00    0.000e+00    1.052e-01    1.155e-02
%    17      68    2.823937e+00    0.000e+00    1.052e-01    4.552e-04
%    18      71    2.821597e+00    0.000e+00    1.061e-01    3.056e-03
%    19      74    2.810384e+00    0.000e+00    1.103e-01    1.467e-02
%    20      77    2.767706e+00    0.000e+00    1.258e-01    5.663e-02
%    21      80    2.749970e+00    0.000e+00    4.026e-02    2.403e-02
%    22      83    2.759103e+00    0.000e+00    2.042e-02    1.232e-02
%    23      86    2.727340e+00    0.000e+00    9.949e-03    3.706e-02
%    24      89    2.726900e+00    0.000e+00    4.000e-03    5.211e-04
%    25      92    2.719008e+00    0.000e+00    4.166e-04    9.247e-03
%    26      95    2.718991e+00    0.000e+00    4.000e-05    2.204e-05
%    27      98    2.718912e+00    0.000e+00    1.986e-05    9.292e-05
%    28     101    2.718912e+00    0.000e+00    4.000e-07    2.827e-09

% Optimization completed: The relative first-order optimality measure, 4.000000e-07,
% is less than options.OptimalityTolerance = 1.000000e-06, and the relative maximum constraint
% violation, 0.000000e+00, is less than options.ConstraintTolerance = 1.000000e-06.

% ----- Finished Run 2 -----

% ----- Running Optimization from Initial Point: [5.00, 5.00] -----
%                                             First-order      Norm of
%  Iter F-count            f(x)  Feasibility   optimality         step
%     0       3    5.187452e+00    0.000e+00    5.382e-01
%     1       6    4.867459e+00    0.000e+00    4.920e-01    4.721e-01
%     2      10    3.371522e+00    0.000e+00    3.981e-01    2.100e+00
%     3      13    3.254745e+00    0.000e+00    5.634e-01    5.080e-01
%     4      17    3.081977e+00    0.000e+00    4.328e-01    1.999e-01
%     5      20    2.898751e+00    0.000e+00    9.556e-02    2.247e-01
%     6      23    2.762744e+00    0.000e+00    3.880e-02    1.560e-01
%     7      26    2.758761e+00    0.000e+00    2.009e-02    4.831e-03
%     8      29    2.719703e+00    0.000e+00    4.970e-03    4.560e-02
%     9      32    2.719311e+00    0.000e+00    2.007e-04    4.673e-04
%    10      35    2.718915e+00    0.000e+00    2.679e-05    4.647e-04
%    11      38    2.718915e+00    0.000e+00    2.000e-06    5.943e-08
%    12      41    2.718911e+00    0.000e+00    1.244e-06    4.646e-06
%    13      44    2.718911e+00    0.000e+00    2.000e-08    8.426e-12

% Optimization completed: The relative first-order optimality measure, 2.000000e-08,
% is less than options.OptimalityTolerance = 1.000000e-06, and the relative maximum constraint
% violation, 0.000000e+00, is less than options.ConstraintTolerance = 1.000000e-06.

% ----- Finished Run 3 -----

%      InitialPoint        OptimalPoint       FunctionValue    FuncEvaluations    ActiveConstraints
%     ______________    __________________    _____________    _______________    _________________

%     "[2.00, 2.00]"    "[3.1667, 2.3333]"       2.7189               40               "g1 g2"     
%     "[8.00, 8.00]"    "[3.1667, 2.3333]"       2.7189              101               "g1 g2"     
%     "[5.00, 5.00]"    "[3.1667, 2.3333]"       2.7189               44               "g1 g2"