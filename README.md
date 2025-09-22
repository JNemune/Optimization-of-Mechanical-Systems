# Optimization of Mechanical Systems - Course Projects

This repository contains all homework assignments for the "Optimization of Mechanical Systems" course at the University of Tehran. The projects cover the modeling, analysis, and solution of complex, non-linear, and constrained optimization problems using analytical methods and numerical algorithms in MATLAB and Python.

### Core Algorithms & Concepts
* **Analytical Methods:** Karush-Kuhn-Tucker (KKT) Conditions, Convexity Analysis
* **Numerical Gradient-Based Methods:** Steepest Descent, BFGS (Quasi-Newton), Conjugate Gradients (CG)
* **Numerical Derivative-Free Methods:** Powell's Method, Nelder-Mead
* **Population-Based Heuristics:** Genetic Algorithms (GA), Particle Swarm Optimization (PSO)
* **Multi-Objective Optimization:** Pareto Fronts, Utopia & Knee Points, Weighted Sum Method, NSGA-II
* **Tools:** MATLAB (Optimization Toolbox), Python (SciPy.optimize, GAVL, PySwarms, Pymoo)

---

## Homework Assignments Overview

| Assignment | Title                                            | Key Concepts & Methods                                  |
| :---       | :----------------------------------------------- | :------------------------------------------------------------------ |
| **[HW1](./HW1/)** | Problem Modeling & Formulation                 | Translation of engineering problems into standard optimization frameworks (objective functions, variables, constraints). |
| **[HW2](./HW2/)** | Constrained Optimization & KKT Conditions        | Graphical analysis, convexity, analytical solution via KKT conditions, comparison of `fmincon` (MATLAB) vs. `SciPy` (Python). |
| **[HW3](./HW3/)** | Unconstrained Gradient-Based Methods           | Performance comparison of BFGS, Steepest Descent, and Conjugate Gradient algorithms on a non-convex function. |
| **[HW4](./HW4/)** | Derivative-Free Methods for Engineering Design   | PID controller tuning using Powell's and Nelder-Mead algorithms with penalty functions for constraints. |
| **[HW5](./HW5/)** | Population-Based Algorithms (GA & PSO)           | Two-stage truss design: **1.** Topology optimization with a Genetic Algorithm. **2.** Sizing optimization with Particle Swarm Optimization. |
| **[HW6](./HW6/)** | Multi-Objective Optimization (NSGA-II)           | Multi-objective heat sink design to minimize temperature and cost. Pareto front generation (NSGA-II) and analysis via the Weighted Sum method. |

---

## Detailed Assignment Descriptions

### [HW1: Problem Modeling & Formulation](./HW1/)
This foundational assignment focused on the critical first step of any optimization task: translating a vaguely defined, real-world problem into a precise mathematical model.
* **Tasks:** Two problems were modeled: the optimal design of a theater (maximizing profit) and the design of a three-level structural scaffold (maximizing strength and total weight capacity).
* **Process:** For each problem, all assumptions were stated, and the design variables, objective function(s), and all relevant constraints (e.g., geometric, material strength, financial) were mathematically formulated into a standard optimization problem structure.

### [HW2: Constrained Optimization & KKT Conditions](./HW2/)
This assignment involved solving a non-linear, constrained optimization problem to test analytical and numerical skills.
* **Analytical Solution:** The problem was solved manually by formulating the Lagrangian and systematically applying the Karush-Kuhn-Tucker (KKT) conditions to identify the optimal point. Convexity of the objective function and feasible region was also analyzed.
* **Numerical Solution:** The same problem was solved using `fmincon` in MATLAB and `scipy.optimize.minimize` in Python to validate the analytical result and compare the robustness of the solvers from various starting points.

### [HW3: Unconstrained Gradient-Based Methods](./HW3/)
The focus of this assignment was the performance comparison of several classical gradient-based algorithms on a complex, non-convex, five-dimensional function.
* **Algorithms Compared:** Steepest Descent, BFGS (a Quasi-Newton method), and Conjugate Gradients (CG).
* **Analysis:** Each algorithm was executed in both MATLAB and Python from multiple different starting points. The results were analyzed based on convergence speed (number of iterations), accuracy (final objective value), and robustness (ability to find the global minimum vs. getting trapped in local minima).

### [HW4: PID Controller Tuning](./HW4/)
This assignment applied derivative-free optimization to a practical control systems problem: tuning a PID controller for a first-order system with uncertainty.
* **Goal:** Optimize the `Kp`, `Ki`, `Kd`, and `N` parameters to maintain a desired rise time while satisfying constraints on overshoot and actuator saturation.
* **Method:** Powell's and Nelder-Mead algorithms were used to minimize cost functions based on performance error. Constraints were handled using penalty functions.

### [HW5: Truss Topology & Sizing Optimization](./HW5/)
A comprehensive project to design a lightweight 2D aluminum truss that could withstand a specific load while meeting stress, buckling, and displacement constraints.
* **Part 1 (Genetic Algorithm):** A variable-length GA was used to determine the optimal placement of nodes from a grid, effectively finding the best structural topology.
* **Part 2 (Particle Swarm Optimization):** With the topology fixed, PSO was used to fine-tune the diameter of each truss member, further reducing total weight while satisfying all structural constraints.

### [HW6: Multi-Objective Heat Sink Design](./HW6/)

This final project tackled a classic engineering trade-off problem: designing an aluminum heat sink for an electric motor to **simultaneously minimize the motor's steady-state temperature and the total manufacturing cost**.
* **Pareto Front Generation:** The NSGA-II (Non-dominated Sorting Genetic Algorithm II) was implemented in both MATLAB (`gamultiobj`) and Python (`pymoo`) to generate the Pareto front, representing the set of all optimal trade-off solutions.
* **Decision Making:** Key points on the front, such as the Utopia Point and the Knee Point (best compromise), were identified to aid in design selection.
* **Weighted Sum Method:** The multi-objective problem was converted into a series of single-objective problems using weighted sums to demonstrate how designer preference can be used to select a specific optimal solution from the Pareto front.