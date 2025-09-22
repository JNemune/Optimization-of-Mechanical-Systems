function [c, ceq] = heatsink_constraints(x)
    % heatsink_constraints Calculates the constraint violations for the heat sink.
    %   The constraints are formulated as c(x) <= 0.
    %
    %   Input:
    %       x: A 1x5 row vector of design variables [t, L, n, W, Y] in mm.
    %
    %   Output:
    %       c: A column vector of inequality constraint values.
    %          c(1): Mass constraint
    %          c(2): Lower bound on fin spacing
    %          c(3): Upper bound on fin spacing
    %       ceq: A vector of equality constraint values (empty for this problem).

    t_mm = x(1);
    L_mm = x(2);
    n = round(x(3)); % n must be an integer
    W_mm = x(4);
    Y_mm = x(5);
    base_thickness_mm = 1;

    t = t_mm / 1000;
    L = L_mm / 1000;
    W = W_mm / 1000;
    Y = Y_mm / 1000;
    base_thickness = base_thickness_mm / 1000;

    % Constants
    rho = 2700;

    c = zeros(3, 1);

    % Constraint 1: Mass (must not exceed 0.685 kg)
    V_base = W * Y * base_thickness;
    V_fins = n * W * L * t;
    V_total = V_base + V_fins;
    mass = rho * V_total;
    c(1) = mass - 0.685;

    % Constraints 2 & 3: Fin spacing (4*t <= spacing <= 8*t)
    % Calculations are done in mm
    spacing = (Y_mm - n * t_mm) / (n - 1);
    c(2) = (4 * t_mm) - spacing; % 4*t <= spacing
    c(3) = spacing - (8 * t_mm); % spacing <= 8*t

    % --- Equality Constraints (none for this problem) ---
    ceq = [];
end
