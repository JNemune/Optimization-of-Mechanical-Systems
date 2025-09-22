import random

import matplotlib.pyplot as plt
import numpy as np
import pyswarms as ps
from anastruct import SystemElements
from pyswarms.utils.plotters import plot_cost_history
from scipy.spatial import Delaunay

random.seed(42)
np.random.seed(42)

OPTIMAL_NODES_A = [0, 5, 8, 12, 18, 24, 67, 114, 127]

E_MODULUS = 70e9
DENSITY = 2700
YIELD_STRESS = 35e6

APPLIED_FORCE = -30e3

TOTAL_LENGTH = 6.0
TOTAL_HEIGHT = 2.0
NODES_PER_ROW = 19
NUM_ROWS = 7
TOTAL_NODES = NODES_PER_ROW * NUM_ROWS
DX = TOTAL_LENGTH / (NODES_PER_ROW - 1)
DY = TOTAL_HEIGHT / (NUM_ROWS - 1)

MAX_DISPLACEMENT_B = 0.007
MIN_SAFETY_FACTOR = 2.0

N_PARTICLES = 20
ITERATIONS = 500
PSO_OPTIONS = {"c1": 0.9, "c2": 2.8, "w": 0.01}

MIN_DIAMETER = 0.01
MAX_DIAMETER = 0.06

NODE_COORDS = np.array(
    [[(n % NODES_PER_ROW) * DX, (n // NODES_PER_ROW) * DY] for n in range(TOTAL_NODES)]
)


def truss_links(nodes):
    tri = Delaunay([NODE_COORDS[i] for i in nodes])
    nodes = tri.points
    edges = set()
    for simplex in tri.simplices:
        for i in range(3):
            edge = tuple(sorted([simplex[i], simplex[(i + 1) % 3]]))
            edges.add(edge)
    edges = list(edges)
    links = [[nodes[nodei], nodes[nodej]] for (nodei, nodej) in edges]
    return links


def objective_function(particles):
    n_particles = particles.shape[0]
    costs = np.zeros(n_particles)

    for i in range(n_particles):
        diameters = particles[i]

        # --- Build the structure for the current particle ---
        ss = SystemElements()
        total_weight = 0.0

        for j, el_nodes in enumerate(FIXED_ELEMENTS):
            D = diameters[j]
            A = np.pi * (D / 2) ** 2
            I = np.pi * (D / 2) ** 4 / 4
            length = np.linalg.norm(el_nodes[0] - el_nodes[1])

            ss.add_element(location=el_nodes, EA=E_MODULUS * A, EI=E_MODULUS * I)
            total_weight += length * A * DENSITY

        # --- Apply supports and loads ---
        try:
            support_node_0_id = ss.find_node_id(NODE_COORDS[0])
            support_node_114_id = ss.find_node_id(NODE_COORDS[114])
            load_node_18_id = ss.find_node_id(NODE_COORDS[18])
            ss.add_support_hinged(node_id=support_node_0_id)
            ss.add_support_hinged(node_id=support_node_114_id)
            ss.point_load(node_id=load_node_18_id, Fy=APPLIED_FORCE)
            ss.solve(geometrical_non_linear=False)
        except Exception:
            costs[i] = 1e10  # Heavy penalty for unsolvable structures
            continue

        # --- Calculate penalties ---
        penalty = 0.0

        # Displacement penalty
        displacement_y = abs(ss.get_node_displacements(node_id=load_node_18_id)["uy"])
        if displacement_y > MAX_DISPLACEMENT_B:
            penalty += 10000 * (
                displacement_y / MAX_DISPLACEMENT_B
            )  # Penalize proportional to violation

        # Stress and buckling penalties
        element_results = ss.get_element_results(verbose=True)
        for k, res in enumerate(element_results):
            D_k = diameters[k]
            A_k = np.pi * (D_k / 2) ** 2
            I_k = np.pi * (D_k / 2) ** 4 / 4

            axial_force = np.mean(res["N"])
            length = res["length"]

            if axial_force is None:
                penalty += 1e6
                continue

            stress = abs(axial_force) / A_k
            sf_stress = YIELD_STRESS / stress if stress > 1e-9 else float("inf")
            if sf_stress < MIN_SAFETY_FACTOR:
                penalty += 100 * (MIN_SAFETY_FACTOR - sf_stress)

            if axial_force < 0:
                # Use standard Euler buckling formula for physical realism
                critical_force = (np.pi**2 * E_MODULUS * I_k) / (length**2)
                sf_buckling = (
                    critical_force / abs(axial_force)
                    if abs(axial_force) > 1e-9
                    else float("inf")
                )
                if sf_buckling < MIN_SAFETY_FACTOR:
                    penalty += 100 * (MIN_SAFETY_FACTOR - sf_buckling)

        costs[i] = total_weight + penalty

    return costs


FIXED_ELEMENTS = truss_links(OPTIMAL_NODES_A)
N_VARIABLES = len(FIXED_ELEMENTS)

lower_bounds = np.ones(N_VARIABLES) * MIN_DIAMETER
upper_bounds = np.ones(N_VARIABLES) * MAX_DIAMETER
bounds = (lower_bounds, upper_bounds)

optimizer = ps.single.GlobalBestPSO(
    n_particles=N_PARTICLES, dimensions=N_VARIABLES, options=PSO_OPTIONS, bounds=bounds
)

cost, pos = optimizer.optimize(objective_function, iters=ITERATIONS, verbose=True)

best_diameters = pos
print(f"Best Cost (Weight + Penalty): {cost:.4f}")
for i, element_nodes in enumerate(FIXED_ELEMENTS):
    start_node = element_nodes[0]
    end_node = element_nodes[1]
    diameter_cm = best_diameters[i] * 100
    
    print(f"  Element ({start_node} -> {end_node}): {diameter_cm:.2f} cm")

ss_final_b = SystemElements()
final_weight_b = 0

for i, el_nodes in enumerate(FIXED_ELEMENTS):
    D = best_diameters[i]
    A = np.pi * (D / 2) ** 2
    I = np.pi * (D / 2) ** 4 / 4
    length = np.linalg.norm(el_nodes[0] - el_nodes[1])

    ss_final_b.add_element(location=el_nodes, EA=E_MODULUS * A, EI=E_MODULUS * I)
    final_weight_b += length * A * DENSITY

# Apply supports and loads
support_node_0_id = ss_final_b.find_node_id(NODE_COORDS[0])
support_node_114_id = ss_final_b.find_node_id(NODE_COORDS[114])
load_node_18_id = ss_final_b.find_node_id(NODE_COORDS[18])
ss_final_b.add_support_hinged(node_id=support_node_0_id)
ss_final_b.add_support_hinged(node_id=support_node_114_id)
ss_final_b.point_load(node_id=load_node_18_id, Fy=APPLIED_FORCE)
ss_final_b.solve()

# Get final properties
final_displacement_b = abs(
    ss_final_b.get_node_displacements(node_id=load_node_18_id)["uy"]
)
min_sf_stress_b = float("inf")
min_sf_buckling_b = float("inf")
results_b = ss_final_b.get_element_results(verbose=True)

for i, res in enumerate(results_b):
    D_i = best_diameters[i]
    A_i = np.pi * (D_i / 2) ** 2
    I_i = np.pi * (D_i / 2) ** 4 / 4
    axial_force = np.mean(res["N"])
    length = res["length"]
    stress = abs(axial_force) / A_i
    if stress > 1e-9:
        min_sf_stress_b = min(min_sf_stress_b, YIELD_STRESS / stress)
    if axial_force < 0:
        critical_force = (np.pi**2 * E_MODULUS * I_i) / (length**2)
        if abs(axial_force) > 1e-9:
            min_sf_buckling_b = min(
                min_sf_buckling_b, critical_force / abs(axial_force)
            )

print(f"Final Weight: {final_weight_b:.2f} kg")
print(
    f"Vertical Displacement at Node 18: {final_displacement_b*1000:.3f} mm (Constraint: < {MAX_DISPLACEMENT_B*1000} mm)"
)
print(
    f"Minimum Stress Safety Factor: {min_sf_stress_b:.2f} (Constraint: >= {MIN_SAFETY_FACTOR})"
)
print(
    f"Minimum Buckling Safety Factor: {min_sf_buckling_b:.2f} (Constraint: >= {MIN_SAFETY_FACTOR})"
)

plot_cost_history(optimizer.cost_history)
plt.title("Convergence of Cost Function (Part B)")
plt.ylabel("Cost (Weight + Penalties)")
plt.show()

# Best Cost (Weight + Penalty): 164.6405
#   Element ([0. 0.] -> [1.66666667 0.        ]):                           5.73 cm
#   Element ([0. 0.] -> [0. 2.]):                                           2.60 cm
#   Element ([4. 0.] -> [4.33333333 2.        ]):                           4.05 cm
#   Element ([1.66666667 0.        ] -> [2.66666667 0.        ]):           5.66 cm
#   Element ([4. 0.] -> [6. 0.]):                                           4.94 cm
#   Element ([1.66666667 0.        ] -> [1.66666667 0.33333333]):           1.96 cm
#   Element ([3.33333333 1.        ] -> [4.33333333 2.        ]):           5.00 cm
#   Element ([1.66666667 0.33333333] -> [0. 2.]):                           3.52 cm
#   Element ([2.66666667 0.        ] -> [4. 0.]):                           5.15 cm
#   Element ([3.33333333 1.        ] -> [0. 2.]):                           5.09 cm
#   Element ([2.66666667 0.        ] -> [3.33333333 1.        ]):           2.40 cm
#   Element ([1.66666667 0.33333333] -> [3.33333333 1.        ]):           5.89 cm
#   Element ([6. 0.] -> [4.33333333 2.        ]):                           5.86 cm
#   Element ([4. 0.] -> [3.33333333 1.        ]):                           4.26 cm
#   Element ([0. 0.] -> [1.66666667 0.33333333]):                           6.00 cm
#   Element ([2.66666667 0.        ] -> [1.66666667 0.33333333]):           3.95 cm
#   Element ([0. 2.] -> [4.33333333 2.        ]):                           5.77 cm
# Final Weight: 164.62 kg
# Vertical Displacement at Node 18: 6.994 mm (Constraint: < 7.0 mm)
# Minimum Stress Safety Factor: 2.00 (Constraint: >= 2.0)
# Minimum Buckling Safety Factor: 2.00 (Constraint: >= 2.0)
