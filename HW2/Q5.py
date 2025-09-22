import numpy as np
import pandas as pd
from scipy.optimize import BFGS, LinearConstraint, NonlinearConstraint, minimize


def f(x):
    x1, x2 = x[0], x[1]
    return (
        -np.exp(-((x1 - 2) ** 2 + (x2 - 3) ** 2))
        - np.exp(-((x1 - 8) ** 2 + (x2 - 6) ** 2))
        + 0.422 * x1
        + 0.745 * x2
        - 0.0259 * x1 * x2
    )


# Linear constraints: lb <= A @ x <= ub
# g1: 2*x1 - x2 - 4 >= 0  => -2*x1 + x2 <= -4
# g2: 2*x1 - 7*x2 + 10 <= 0
g12_matrix = np.array([[-2, 1], [2, -7]])
g12_lb = np.array([-np.inf, -np.inf])
g12_ub = np.array([-4, -10])
g12_constraints = LinearConstraint(g12_matrix, g12_lb, g12_ub)


# Nonlinear constraint: lb <= fun(x) <= ub
# g3: (x1 - 2)^2 + x2^2 - 100 <= 0
def g3_fun(x):
    return (x[0] - 2) ** 2 + x[1] ** 2


g3_lb = -np.inf
g3_ub = 100
g3_constraints = NonlinearConstraint(g3_fun, g3_lb, g3_ub)

constraints = [g12_constraints, g3_constraints]

# Initial Points
initial_points = [np.array([2, 2]), np.array([8, 8]), np.array([5, 5])]

results_data = []

for i, x0 in enumerate(initial_points):
    print(f"----- Running Optimization from Initial Point: {x0} -----")

    result = minimize(
        f,
        x0,
        method="trust-constr",
        jac="2-point",  # Two-point finite difference for gradient
        hess=BFGS(),  # BFGS for Hessian approximation
        constraints=constraints,
        options={"verbose": 2},  # Display detailed output
    )
    print(f"----- Finished Run {i+1} -----\n")

    x_opt = result.x

    active_constraints_list = []
    tol = 1e-2  # Tolerance for checking active constraints

    linear_vals = g12_matrix @ x_opt
    if abs(linear_vals[0] - g12_ub[0]) < tol:
        active_constraints_list.append("g1")
    if abs(linear_vals[1] - g12_ub[1]) < tol:
        active_constraints_list.append("g2")

    nonlinear_val = g3_fun(x_opt)
    if abs(nonlinear_val - g3_ub) < tol:
        active_constraints_list.append("g3")

    active_str = (
        ", ".join(active_constraints_list) if active_constraints_list else "None"
    )

    results_data.append(
        {
            "InitialPoint": f"[{x0[0]:.2f}, {x0[1]:.2f}]",
            "OptimalPoint": f"[{x_opt[0]:.4f}, {x_opt[1]:.4f}]",
            "FunctionValue": result.fun,
            "FuncEvaluations": result.nfev,
            "ActiveConstraints": active_str,
        }
    )

results_df = pd.DataFrame(results_data)
print(results_df.to_string())

# ----- Running Optimization from Initial Point: [2 2] -----
# | niter |f evals|CG iter|  obj func   |tr radius |   opt    |  c viol  |
# |-------|-------|-------|-------------|----------|----------|----------|
# |   1   |   3   |   0   | +1.8625e+00 | 1.00e+00 | 4.26e-02 | 2.00e+00 |
# |   2   |   6   |   1   | +1.9885e+00 | 7.00e+00 | 1.03e-02 | 1.56e+00 |
# |   3   |   9   |   2   | +1.9885e+00 | 7.49e-01 | 1.03e-02 | 1.56e+00 |
# |   4   |  12   |   3   | +2.4870e+00 | 1.50e+00 | 2.60e-03 | 5.96e-01 |
# |   5   |  15   |   4   | +2.8828e+00 | 1.50e+00 | 2.52e-03 | 0.00e+00 |
# |   6   |  18   |   5   | +2.9132e+00 | 1.96e+00 | 3.66e-04 | 0.00e+00 |
# |   7   |  18   |   5   | +2.9132e+00 | 9.82e+00 | 1.28e-02 | 0.00e+00 |
# |   8   |  21   |   6   | +2.7797e+00 | 9.82e+00 | 6.16e-04 | 0.00e+00 |
# |   9   |  24   |   7   | +2.7588e+00 | 9.82e+00 | 1.14e-05 | 0.00e+00 |
# |  10   |  24   |   7   | +2.7588e+00 | 4.91e+01 | 5.52e-04 | 0.00e+00 |
# |  11   |  27   |   8   | +2.7274e+00 | 4.91e+01 | 3.25e-06 | 0.00e+00 |
# |  12   |  27   |   8   | +2.7274e+00 | 2.45e+02 | 2.79e-05 | 0.00e+00 |
# |  13   |  30   |   9   | +2.7206e+00 | 2.45e+02 | 4.60e-07 | 0.00e+00 |
# |  14   |  30   |   9   | +2.7206e+00 | 1.23e+03 | 1.48e-06 | 0.00e+00 |
# |  15   |  33   |  10   | +2.7194e+00 | 1.23e+03 | 7.12e-08 | 0.00e+00 |
# |  16   |  36   |  11   | +2.7192e+00 | 1.23e+03 | 7.29e-09 | 0.00e+00 |

# `gtol` termination condition is satisfied.
# Number of iterations: 16, function evaluations: 36, CG iterations: 11, optimality: 7.29e-09, constraint violation: 0.00e+00, execution time: 0.059 s.
# ----- Finished Run 1 -----

# ----- Running Optimization from Initial Point: [8 8] -----
# | niter |f evals|CG iter|  obj func   |tr radius |   opt    |  c viol  |
# |-------|-------|-------|-------------|----------|----------|----------|
# |   1   |   3   |   0   | +7.6601e+00 | 1.00e+00 | 1.48e-01 | 0.00e+00 |
# |   2   |   6   |   2   | +7.5718e+00 | 7.00e+00 | 1.48e-01 | 0.00e+00 |
# |   3   |   9   |   4   | +7.3040e+00 | 7.00e+00 | 2.34e-01 | 0.00e+00 |
# |   4   |  12   |   6   | +6.3726e+00 | 7.00e+00 | 4.93e-01 | 0.00e+00 |
# |   5   |  18   |   8   | +6.3726e+00 | 1.23e+00 | 4.93e-01 | 0.00e+00 |
# |   6   |  21   |   9   | +6.3434e+00 | 1.23e+00 | 4.67e-01 | 0.00e+00 |
# |   7   |  24   |  10   | +6.3434e+00 | 1.23e+00 | 4.67e-01 | 0.00e+00 |
# |   8   |  30   |  12   | +5.8947e+00 | 2.45e+00 | 8.16e-01 | 0.00e+00 |
# |   9   |  33   |  14   | +5.5746e+00 | 2.45e+00 | 2.66e-01 | 0.00e+00 |
# |  10   |  36   |  16   | +5.5084e+00 | 2.45e+00 | 4.17e-02 | 0.00e+00 |
# |  11   |  36   |  16   | +5.5084e+00 | 1.23e+01 | 5.09e-02 | 0.00e+00 |
# |  12   |  39   |  17   | +5.5069e+00 | 1.23e+01 | 1.07e-02 | 0.00e+00 |
# |  13   |  39   |  17   | +5.5069e+00 | 6.13e+01 | 1.21e-02 | 0.00e+00 |
# |  14   |  42   |  18   | +5.5067e+00 | 6.13e+01 | 2.04e-03 | 0.00e+00 |
# |  15   |  42   |  18   | +5.5067e+00 | 3.07e+02 | 1.66e-03 | 0.00e+00 |
# |  16   |  45   |  19   | +5.5067e+00 | 3.07e+02 | 3.51e-04 | 0.00e+00 |
# |  17   |  45   |  19   | +5.5067e+00 | 1.53e+03 | 3.58e-04 | 0.00e+00 |
# |  18   |  48   |  20   | +5.5067e+00 | 1.53e+03 | 1.82e-05 | 0.00e+00 |
# |  19   |  48   |  20   | +5.5067e+00 | 7.67e+03 | 3.43e-05 | 0.00e+00 |
# |  20   |  51   |  21   | +5.5067e+00 | 7.67e+03 | 1.19e-06 | 0.00e+00 |
# |  21   |  51   |  21   | +5.5067e+00 | 3.83e+04 | 3.38e-06 | 0.00e+00 |
# |  22   |  51   |  21   | +5.5067e+00 | 1.92e+05 | 4.03e-06 | 0.00e+00 |
# |  23   |  54   |  22   | +5.5067e+00 | 1.92e+05 | 6.64e-07 | 0.00e+00 |
# |  24   |  54   |  22   | +5.5067e+00 | 9.59e+05 | 6.75e-07 | 0.00e+00 |
# |  25   |  57   |  23   | +5.5067e+00 | 9.59e+05 | 1.19e-07 | 0.00e+00 |
# |  26   |  57   |  23   | +5.5067e+00 | 4.79e+06 | 1.45e-07 | 0.00e+00 |
# |  27   |  60   |  24   | +5.5067e+00 | 4.79e+06 | 1.45e-08 | 0.00e+00 |
# |  28   |  60   |  24   | +5.5067e+00 | 2.40e+07 | 1.50e-08 | 0.00e+00 |
# |  29   |  63   |  25   | +5.5067e+00 | 2.40e+07 | 7.45e-09 | 0.00e+00 |

# `gtol` termination condition is satisfied.
# Number of iterations: 29, function evaluations: 63, CG iterations: 25, optimality: 7.45e-09, constraint violation: 0.00e+00, execution time: 0.19 s.
# ----- Finished Run 2 -----

# ----- Running Optimization from Initial Point: [5 5] -----
# | niter |f evals|CG iter|  obj func   |tr radius |   opt    |  c viol  |
# |-------|-------|-------|-------------|----------|----------|----------|
# |   1   |   3   |   0   | +5.1875e+00 | 1.00e+00 | 5.72e-01 | 0.00e+00 |
# |   2   |   6   |   1   | +4.9645e+00 | 4.56e+00 | 4.96e-01 | 0.00e+00 |
# d:\J Nemune\darsi\spring1404\.venv\Lib\site-packages\scipy\optimize\_differentiable_functions.py:552: UserWarning: delta_grad == 0.0. Check if the approximated function is linear. If the function is linear better results can be obtained by defining the Hessian as zero instead of using quasi-Newton approximations.
#   self.H.update(delta_x, delta_g)
# |   3   |  12   |   2   | +4.9645e+00 | 6.00e-01 | 4.96e-01 | 0.00e+00 |
# |   4   |  15   |   3   | +4.5868e+00 | 1.20e+00 | 4.44e-01 | 0.00e+00 |
# |   5   |  21   |   4   | +3.8377e+00 | 8.41e+00 | 2.10e-01 | 0.00e+00 |
# |   6   |  24   |   6   | +3.8377e+00 | 8.41e-01 | 2.10e-01 | 0.00e+00 |
# |   7   |  30   |   7   | +3.4042e+00 | 5.88e+00 | 1.15e-01 | 0.00e+00 |
# |   8   |  36   |   8   | +2.9007e+00 | 8.47e+00 | 1.51e-03 | 0.00e+00 |
# |   9   |  36   |   8   | +2.9007e+00 | 4.23e+01 | 1.12e-02 | 0.00e+00 |
# |  10   |  39   |   9   | +2.7612e+00 | 4.23e+01 | 2.68e-04 | 0.00e+00 |
# |  11   |  42   |  11   | +2.7588e+00 | 4.23e+01 | 3.07e-06 | 0.00e+00 |
# |  12   |  42   |  11   | +2.7588e+00 | 2.12e+02 | 5.63e-04 | 0.00e+00 |
# |  13   |  45   |  12   | +2.7270e+00 | 2.12e+02 | 4.71e-07 | 0.00e+00 |
# |  14   |  45   |  12   | +2.7270e+00 | 1.06e+03 | 2.27e-05 | 0.00e+00 |
# |  15   |  48   |  13   | +2.7205e+00 | 1.06e+03 | 3.63e-08 | 0.00e+00 |
# |  16   |  48   |  13   | +2.7205e+00 | 5.29e+03 | 9.62e-07 | 0.00e+00 |
# |  17   |  51   |  14   | +2.7192e+00 | 5.29e+03 | 9.79e-09 | 0.00e+00 |

# `gtol` termination condition is satisfied.
# Number of iterations: 17, function evaluations: 51, CG iterations: 14, optimality: 9.79e-09, constraint violation: 0.00e+00, execution time: 0.049 s.
# ----- Finished Run 3 -----

#    InitialPoint      OptimalPoint  FunctionValue  FuncEvaluations ActiveConstraints
# 0  [2.00, 2.00]  [3.1669, 2.3335]       2.719168               36            g1, g2
# 1  [8.00, 8.00]  [7.8458, 5.6957]       5.506682               63              None
# 2  [5.00, 5.00]  [3.1669, 2.3336]       2.719238               51            g1, g2
