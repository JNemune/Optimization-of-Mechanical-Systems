function objectives = heatsink_obj(x)
    % heatsink_obj Calculates the objective functions for the heat sink problem.
    %
    %   Input:
    %       x: A 1x5 row vector of design variables [t, L, n, W, Y] in mm.
    %
    %   Output:
    %       objectives: A 1x2 row vector containing the two objective values:
    %                   [Temperature (T), Cost (Z)].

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
    P_motor = 1000;
    eta = 0.89;
    Q_total = P_motor * (1 - eta);
    T_inf = 25;
    rho = 2700;
    k = 201;
    cost_per_kg = 3;
    h = 70;

    % Temperature (T)
    Ac = W * t;
    P = 2 * (W + t);
    m = sqrt((h * P) / (k * Ac));

    numerator = sinh(m * L) + (h / (m * k)) * cosh(m * L);
    denominator = cosh(m * L) + (h / (m * k)) * sinh(m * L);
    G_th_fin = sqrt(h * P * k * Ac) * (numerator / denominator);

    A_no_fin = (W * Y) - n * (W * t);
    G_th_nofin = h * A_no_fin;

    G_th_total = n * G_th_fin + G_th_nofin;

    T = T_inf + Q_total / G_th_total;

    % Cost (Z)
    V_base = W * Y * base_thickness;
    V_fins = n * W * L * t;
    V_total = V_base + V_fins;
    mass = rho * V_total;

    Z_material = mass * cost_per_kg;
    Z_d = 0.019 * (n * L_mm * sqrt(t_mm) + Y_mm); % Uses mm
    Z = Z_material + Z_d;

    % Return
    objectives = [T, Z];
end
