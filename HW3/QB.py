import time

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import minimize


def objective_function(X):
    """
    f(X) = sum_{i=1 to 5} (7*i*cos^2((x_i - 0.3*i)^2) + (x_i - 0.6*i)^4 + exp(-i*x_i^2))
    """
    total = 0
    for i in range(5):
        term1 = 7 * i * (np.cos((X[i] - 0.3 * i) ** 2)) ** 2
        term2 = (X[i] - 0.6 * i) ** 4
        term3 = np.exp(-i * X[i] ** 2)
        total += term1 + term2 + term3
    return total


iteration_f_values = []


def callback_function(xk):
    """
    Callback function called after each iteration of the optimizer.
    """
    f_val = objective_function(xk)
    iteration_f_values.append(f_val)


start_points = [
    np.ones(5),
    np.array([-5, 6, -2, 8, -9]),
    10 * np.ones(5),
]

algorithms = ["BFGS", "CG"]

for alg_name in algorithms:
    for i, x0 in enumerate(start_points):
        iteration_f_values.clear()

        iteration_f_values.append(objective_function(x0))

        print("-----------------------------------------------------")
        print(f"Algorithm: {alg_name}")
        print(f"Starting Point: {np.array2string(x0, precision=2)}")

        start_time = time.time()
        result = minimize(
            objective_function,
            x0,
            method=alg_name,
            jac="2-point",  # Use numerical approximation for the gradient
            callback=callback_function,
            tol=1e-9,
            options={"maxiter": 2000, "disp": False},
        )
        elapsed_time = time.time() - start_time

        print("Found Minimum Point (X_min):")
        print(result.x)
        print(f"Function Value at Minimum (f_min): {result.fun:.6f}")

        print("Algorithm Statistics:")
        print(f" - Iterations: {result.nit}")
        print(f" - Function Evaluations: {result.nfev}")
        print(f" - Elapsed Time: {elapsed_time:.4f} seconds")

        print("Termination Condition:")
        print(f" - Success: {result.success}")
        print(f" - Reason: {result.message}")

        plt.figure(figsize=(10, 6))
        plt.plot(range(len(iteration_f_values)), iteration_f_values, marker=".")
        plt.title(
            f"Algorithm: {alg_name}Start Point: {np.array2string(x0, precision=1)}"
        )
        plt.xlabel("Iteration")
        plt.ylabel("Function Value: f(X)")
        plt.grid(True)
        plt.tight_layout()

        filename = f"python_{alg_name}_StartPoint_{i+1}.png"
        plt.savefig(filename)
        plt.close()

# -----------------------------------------------------
# Algorithm: BFGS
# Starting Point: [1. 1. 1. 1. 1.]
# Found Minimum Point (X_min):
# [1.43588555e-03 2.36838014e+00 1.84715119e+00 2.15264889e+00
#  3.36736469e+00]
# Function Value at Minimum (f_min): 13.098913
# Algorithm Statistics:
#  - Iterations: 32
#  - Function Evaluations: 330
#  - Elapsed Time: 0.0369 seconds
# Termination Condition:
#  - Success: False
#  - Reason: Desired error not necessarily achieved due to precision loss.
# -----------------------------------------------------
# Algorithm: BFGS
# Starting Point: [-5  6 -2  8 -9]
# Found Minimum Point (X_min):
# [ 0.00327275  1.51987681 -0.51543939 -0.19751123  2.4533124 ]
# Function Value at Minimum (f_min): 32.054923
# Algorithm Statistics:
#  - Iterations: 56
#  - Function Evaluations: 540
#  - Elapsed Time: 0.0458 seconds
# Termination Condition:
#  - Success: True
#  - Reason: Optimization terminated successfully.
# -----------------------------------------------------
# Algorithm: BFGS
# Starting Point: [10. 10. 10. 10. 10.]
# Found Minimum Point (X_min):
# [ 0.00560255  1.51987681 -0.51543939  5.00420423  5.32962364]
# Function Value at Minimum (f_min): 196.734747
# Algorithm Statistics:
#  - Iterations: 77
#  - Function Evaluations: 774
#  - Elapsed Time: 0.1041 seconds
# Termination Condition:
#  - Success: False
#  - Reason: Desired error not necessarily achieved due to precision loss.
# -----------------------------------------------------
# Algorithm: CG
# Starting Point: [1. 1. 1. 1. 1.]
# Found Minimum Point (X_min):
# [0.01137238 1.51987684 1.84715121 3.06059733 2.45331239]
# Function Value at Minimum (f_min): 4.609119
# Algorithm Statistics:
#  - Iterations: 200
#  - Function Evaluations: 2418
#  - Elapsed Time: 0.2008 seconds
# Termination Condition:
#  - Success: False
#  - Reason: Desired error not necessarily achieved due to precision loss.
# -----------------------------------------------------
# Algorithm: CG
# Starting Point: [-5  6 -2  8 -9]
# Found Minimum Point (X_min):
# [0.01267644 1.51987685 1.84715121 3.6818851  2.4533124 ]
# Function Value at Minimum (f_min): 14.861977
# Algorithm Statistics:
#  - Iterations: 177
#  - Function Evaluations: 2241
#  - Elapsed Time: 0.1972 seconds
# Termination Condition:
#  - Success: False
#  - Reason: Desired error not necessarily achieved due to precision loss.
# -----------------------------------------------------
# Algorithm: CG
# Starting Point: [10. 10. 10. 10. 10.]
# Found Minimum Point (X_min):
# [-0.01154746 -0.80061937 -0.51543942  2.15264896  4.93874271]
# Function Value at Minimum (f_min): 59.187619
# Algorithm Statistics:
#  - Iterations: 183
#  - Function Evaluations: 2380
#  - Elapsed Time: 0.1716 seconds
# Termination Condition:
#  - Success: False
#  - Reason: Desired error not necessarily achieved due to precision loss.
