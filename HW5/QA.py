import random

import matplotlib.pyplot as plt
import numpy as np
from anastruct import SystemElements
from Gavl import Gavl
from scipy.spatial import Delaunay

random.seed(42)
np.random.seed(42)


E_MODULUS = 70e9
DENSITY = 2700
YIELD_STRESS = 35e6

MEMBER_DIAMETER = 0.06
MEMBER_AREA = np.pi * (MEMBER_DIAMETER / 2) ** 2
MEMBER_I = np.pi * (MEMBER_DIAMETER / 2) ** 4 / 4
APPLIED_FORCE = -30e3

TOTAL_LENGTH = 6.0
TOTAL_HEIGHT = 2.0
NODES_PER_ROW = 19
NUM_ROWS = 7
TOTAL_NODES = NODES_PER_ROW * NUM_ROWS
DX = TOTAL_LENGTH / (NODES_PER_ROW - 1)
DY = TOTAL_HEIGHT / (NUM_ROWS - 1)

MANDATORY_NODES = [0, 18, 114]

MAX_DISPLACEMENT = 0.006
MIN_SAFETY_FACTOR = 2.0

W_MIN = 109.53
W_MAX = 312.77

POPULATION_SIZE = 50
GENERATIONS = 100
MUTATION_PROBABILITY = 0.2
ELITISM_RATIO = 0.2
CHROMOSOME_LEN_MIN = 0
CHROMOSOME_LEN_MAX = 130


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


def calculate_fitness(chromosome):
    current_nodes = list(set(MANDATORY_NODES + list(chromosome)))
    links = truss_links(current_nodes)

    ss = SystemElements(EA=E_MODULUS * MEMBER_AREA, EI=E_MODULUS * MEMBER_I)

    for link in links:
        ss.add_element(location=link)

    support_node_0_id = ss.find_node_id(NODE_COORDS[0])
    support_node_114_id = ss.find_node_id(NODE_COORDS[114])
    ss.add_support_hinged(node_id=support_node_0_id)
    ss.add_support_hinged(node_id=support_node_114_id)

    load_node_18_id = ss.find_node_id(NODE_COORDS[18])
    ss.point_load(node_id=load_node_18_id, Fy=APPLIED_FORCE)

    ss.solve(max_iter=5000, geometrical_non_linear=False)

    total_length = sum(el.l for el in ss.element_map.values())
    weight = total_length * MEMBER_AREA * DENSITY
    normalized_weight = (weight - W_MIN) / (W_MAX - W_MIN)
    # print(f"\twight: {normalized_weight} ({weight})")

    penalty = 0.0

    displacement_y = abs(ss.get_node_displacements(node_id=load_node_18_id)["uy"])
    if displacement_y > MAX_DISPLACEMENT:
        penalty += displacement_y / MAX_DISPLACEMENT
        # print(
        #     f"\t\tdisplacement 18 penalty: {displacement_y / MAX_DISPLACEMENT} ({displacement_y})"
        # )

    element_results = ss.get_element_results(verbose=True)
    for el_res in element_results:
        axial_force = np.mean(el_res["N"])
        length = el_res["length"]

        stress = abs(axial_force) / MEMBER_AREA
        if stress > 1e-9:
            sf_stress = YIELD_STRESS / stress
            if sf_stress < MIN_SAFETY_FACTOR:
                penalty += MIN_SAFETY_FACTOR / sf_stress
                # print(
                #     f"\t\tstress penalty: {MIN_SAFETY_FACTOR / sf_stress} ({sf_stress})"
                # )

        if axial_force < 0:
            critical_force = (np.pi**2 * E_MODULUS * MEMBER_I) / (length**2)
            if abs(axial_force) > 1e-9:
                sf_buckling = critical_force / abs(axial_force)
                if sf_buckling < MIN_SAFETY_FACTOR:
                    penalty += MIN_SAFETY_FACTOR / sf_buckling
                    # print(
                    #     f"\t\tbuckling penalty: {MIN_SAFETY_FACTOR / sf_buckling} ({sf_buckling})"
                    # )

    # print(f"normalized_wight: {normalized_weight}, penalty: {penalty}")
    return normalized_weight + penalty


ga = Gavl.Gavl()

gene_pool = list(set(range(TOTAL_NODES)) - set(MANDATORY_NODES))

ga.set_hyperparameter("size_population", POPULATION_SIZE)
ga.set_hyperparameter("min_length_chromosome", CHROMOSOME_LEN_MIN)
ga.set_hyperparameter("max_length_chromosome", CHROMOSOME_LEN_MAX)
ga.set_hyperparameter("fitness", calculate_fitness)
ga.set_hyperparameter("possible_genes", gene_pool)
ga.set_hyperparameter(
    "termination_criteria", {"max_num_generation_reached": GENERATIONS}
)
ga.set_hyperparameter("repeated_genes_allowed", 0)
ga.set_hyperparameter("minimize", 1)
ga.set_hyperparameter("elitism_rate", ELITISM_RATIO)
ga.set_hyperparameter("mutation_rate", MUTATION_PROBABILITY)
ga.set_hyperparameter("mutation_type", "both")

best_individual = ga.optimize()

best_chromosome = best_individual.chromosome
best_fitness = best_individual.fitness_value
_, _, historic_fitness, _ = ga.get_results()

print(f"Best Fitness Score: {best_fitness:.4f}")
print(f"Node indices in best solution: {sorted(MANDATORY_NODES + best_chromosome)}")

final_nodes = MANDATORY_NODES + best_chromosome
links = truss_links(final_nodes)

ss_final = SystemElements(EA=E_MODULUS * MEMBER_AREA, EI=E_MODULUS * MEMBER_I)

for link in links:
    ss_final.add_element(location=link)

support_node_0_id = ss_final.find_node_id(NODE_COORDS[0])
support_node_114_id = ss_final.find_node_id(NODE_COORDS[114])
load_node_18_id = ss_final.find_node_id(NODE_COORDS[18])

ss_final.add_support_hinged(node_id=support_node_0_id)
ss_final.add_support_hinged(node_id=support_node_114_id)
ss_final.point_load(node_id=load_node_18_id, Fy=APPLIED_FORCE)
ss_final.solve()

final_weight = sum(el.l for el in ss_final.element_map.values()) * MEMBER_AREA * DENSITY
final_displacement = abs(ss_final.get_node_displacements(node_id=load_node_18_id)["uy"])

min_sf_stress = float("inf")
min_sf_buckling = float("inf")
results = ss_final.get_element_results(verbose=True)
for res in results:
    axial_force = np.mean(res["N"])
    length = res["length"]

    stress = abs(axial_force) / MEMBER_AREA
    if stress > 1e-9:
        min_sf_stress = min(min_sf_stress, YIELD_STRESS / stress)
    if axial_force < 0:
        critical_force = (np.pi**2 * E_MODULUS * MEMBER_I) / (length**2)
        if abs(axial_force) > 1e-9:
            min_sf_buckling = min(min_sf_buckling, critical_force / abs(axial_force))

print(f"Final Weight: {final_weight:.2f} kg")
print(
    f"Vertical Displacement at Node 18: {final_displacement*1000:.3f} mm (Constraint: < {MAX_DISPLACEMENT*1000} mm)"
)
print(
    f"Minimum Stress Safety Factor: {min_sf_stress:.2f} (Constraint: >= {MIN_SAFETY_FACTOR})"
)
print(
    f"Minimum Buckling Safety Factor: {min_sf_buckling:.2f} (Constraint: >= {MIN_SAFETY_FACTOR})"
)

fig_structure = ss_final.show_structure(show=True)

plt.plot(historic_fitness)
plt.title("Convergence of Fitness Function (Part A)")
plt.xlabel("Generation")
plt.ylabel("Best Fitness Score")
plt.grid(True)
plt.show()

# Best Fitness Score: 0.6580
# Node indices in best solution: [0, 6, 9, 18, 25, 84, 109, 114, 125]
# Final Weight: 243.26 kg
# Vertical Displacement at Node 18: 5.488 mm (Constraint: < 6.0 mm)
# Minimum Stress Safety Factor: 2.18 (Constraint: >= 2.0)
# Minimum Buckling Safety Factor: 2.04 (Constraint: >= 2.0)
