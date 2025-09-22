import matplotlib.pyplot as plt
import numpy as np
from pymoo.algorithms.soo.nonconvex.ga import GA
from pymoo.core.problem import Problem
from pymoo.core.variable import Integer, Real
from pymoo.optimize import minimize
from pymoo.termination import get_termination
from Q2 import HeatsinkProblem


class HeatsinkWeightedProblem(Problem):
    def __init__(self, w):
        self.w = w
        super().__init__(
            n_var=5,  # [t, L, n, W, Y]
            n_obj=1,  # [Temperature, Cost]
            n_constr=3,  # [mass, spacing_lower, spacing_upper]
            xl=np.array([1, 10, 2.5, 80, 100]),  # xl Lower bounds in mm
            xu=np.array([5, 100, 10.5, 100, 150]),  # xu: upper bounds in mm
        )

    def _evaluate(self, x, out, *args, **kwargs):
        t_mm = x[:, 0]
        L_mm = x[:, 1]
        n = np.round(x[:, 2])  # n must be an integer
        W_mm = x[:, 3]
        Y_mm = x[:, 4]
        base_thickness_mm = 1

        t, L, W, Y, base_thickness = (
            t_mm / 1000,
            L_mm / 1000,
            W_mm / 1000,
            Y_mm / 1000,
            base_thickness_mm / 1000,
        )

        P_motor, eta, T_inf, rho, k, cost_per_kg, h = (
            1000.0,
            0.89,
            25.0,
            2700.0,
            201.0,
            3.0,
            70.0,
        )
        Q_total = P_motor * (1 - eta)

        Ac = W * t
        P = 2 * (W + t)
        m = np.sqrt((h * P) / (k * Ac))

        numerator = np.tanh(m * L) + (h / (m * k))
        denominator = 1 + (h / (m * k)) * np.tanh(m * L)
        G_th_fin = np.sqrt(h * P * k * Ac) * (numerator / denominator)

        A_no_fin = (W * Y) - (n * W * t)
        G_th_nofin = h * A_no_fin
        G_th_total = (n * G_th_fin) + G_th_nofin
        T = T_inf + Q_total / G_th_total

        V_base = W * Y * base_thickness
        V_fins = n * W * L * t
        mass = rho * (V_base + V_fins)
        Z_material = mass * cost_per_kg
        Z_die = 0.019 * (n * L_mm * np.sqrt(t_mm) + Y_mm)
        Z = Z_material + Z_die

        # Single weighted objective
        weighted_obj = self.w[0] * T + self.w[1] * Z

        # Constraints
        g1 = mass - 0.685
        spacing = (Y_mm - n * t_mm) / (n - 1 + 1e-9)
        g2 = (4 * t_mm) - spacing
        g3 = spacing - (8 * t_mm)

        out["F"] = weighted_obj
        out["G"] = np.column_stack([g1, g2, g3])


# Load the Pareto Front from Section 2
try:
    data = np.load("pareto_results_py.npz")
    f_pareto = data["f_pareto"]
except FileNotFoundError:
    print("Could not find 'pareto_results_py.npz'.")
    print("Please run the Section 2 Python script first to generate this file.")
    exit()

# Weights
weights = np.array([[0.1, 0.9], [0.3, 0.7], [0.5, 0.5], [0.6, 0.4]])

# Final T and Z for each optimal point
optimal_points = []
multi_obj_problem = HeatsinkProblem()

for i, w in enumerate(weights):
    problem = HeatsinkWeightedProblem(w=w)

    algorithm = GA(pop_size=100)
    termination = get_termination("n_gen", 200)

    res = minimize(problem, algorithm, termination, seed=1, verbose=False)

    x_opt = res.X

    out = {}
    multi_obj_problem._evaluate(x_opt.reshape(1, -1), out)
    T_opt, Z_opt = out["F"][0]

    optimal_points.append([T_opt, Z_opt])

    print(f"Weights w1={w[0]}, w2={w[1]}...")
    print(f"  - Optimal Weighted Sum (f): {res.F[0]:.4f}")
    print(f"  - Corresponding Temp (T):   {T_opt:.4f} °C")
    print(f"  - Corresponding Cost (Z):   {Z_opt:.4f}")
    print(f"  - Optimal Design [t, L, n, W, Y]:")
    print(
        f"    t = {x_opt[0]:.4f} mm, L = {x_opt[1]:.4f} mm, n = {int(x_opt[2])}, W = {x_opt[3]:.4f} mm, Y = {x_opt[4]:.4f} mm"
    )

optimal_points = np.array(optimal_points)

# Plot
plt.figure(figsize=(10, 7))
plt.scatter(
    f_pareto[:, 0],
    f_pareto[:, 1],
    s=40,
    facecolors="b",
    edgecolors="b",
    label="Pareto Front (Sec 2)",
)
plt.scatter(
    optimal_points[:, 0],
    optimal_points[:, 1],
    s=150,
    c="r",
    marker="D",
    ec="black",
    label="Weighted Sum Optima",
)

for i, w in enumerate(weights):
    label = f" w=[{w[0]}, {w[1]}]"
    plt.text(
        optimal_points[i, 0],
        optimal_points[i, 1],
        label,
        fontsize=9,
        verticalalignment="top",
        horizontalalignment="left",
    )

plt.title("Weighted Sum Optimal Points on the Pareto Front", fontsize=16)
plt.xlabel("Objective 1: Steady-State Temperature T (°C)", fontsize=12)
plt.ylabel("Objective 2: Total Cost Z", fontsize=12)
plt.legend()
plt.grid(True)
plt.show()

# Weights w1=0.1, w2=0.9...
#   - Optimal Weighted Sum (f): 11.2766
#   - Corresponding Temp (T):   66.7121 °C
#   - Corresponding Cost (Z):   5.1171
#   - Optimal Design [t, L, n, W, Y]:
#     t = 1.2197 mm, L = 14.2732 mm, n = 10, W = 100.0000 mm, Y = 100.0000 mm
# Weights w1=0.3, w2=0.7...
#   - Optimal Weighted Sum (f): 21.1612
#   - Corresponding Temp (T):   50.5708 °C
#   - Corresponding Cost (Z):   8.5570
#   - Optimal Design [t, L, n, W, Y]:
#     t = 1.2195 mm, L = 29.9321 mm, n = 10, W = 100.0000 mm, Y = 100.0000 mm
# Weights w1=0.5, w2=0.5...
#   - Optimal Weighted Sum (f): 28.7523
#   - Corresponding Temp (T):   45.6419 °C
#   - Corresponding Cost (Z):   11.8627
#   - Optimal Design [t, L, n, W, Y]:
#     t = 1.3070 mm, L = 42.7540 mm, n = 10, W = 100.0000 mm, Y = 107.1760 mm
# Weights w1=0.6, w2=0.4...
#   - Optimal Weighted Sum (f): 31.8409
#   - Corresponding Temp (T):   42.9481 °C
#   - Corresponding Cost (Z):   15.1801
#   - Optimal Design [t, L, n, W, Y]:
#     t = 1.6684 mm, L = 48.1587 mm, n = 10, W = 100.0000 mm, Y = 136.8113 mm
