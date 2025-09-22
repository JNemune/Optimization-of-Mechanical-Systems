clear; clc; close all;

% [t, L, n, W, Y] in mm
design_points_mm = [
                    1, 10, 5, 82, 104;
                    3, 40, 6, 87, 112;
                    4, 50, 7, 96, 120;
                    5, 100, 8, 100, 126
                    ];

num_points = size(design_points_mm, 1);
results_T = zeros(num_points, 1);
results_Z = zeros(num_points, 1);
feasibility_str = cell(num_points, 1);

for i = 1:num_points
    x = design_points_mm(i, :);

    objectives = heatsink_obj(x);
    T = objectives(1);
    Z = objectives(2);

    [c, ~] = heatsink_constraints(x);
    is_feasible = all(c <= 0);

    % --- 3. Store Results for Display ---
    results_T(i) = T;
    results_Z(i) = Z;

    if is_feasible
        feasibility_str{i} = 'Yes';
    else
        feasibility_str{i} = 'No';
    end

end

% --- Display the Completed Table for Section 1 ---
fprintf('| %-6s | %-6s | %-3s | %-6s | %-6s || %-15s | %-12s | %-12s |\n', ...
    't (mm)', 'L (mm)', 'n', 'W (mm)', 'Y (mm)', 'T (deg C)', 'Z (cost)', 'Feasible?');

for i = 1:num_points
    fprintf('| %-6.0f | %-6.0f | %-3.0f | %-6.0f | %-6.0f || %-15.4f | %-12.4f | %-12s |\n', ...
        design_points_mm(i, 1), ...
        design_points_mm(i, 2), ...
        design_points_mm(i, 3), ...
        design_points_mm(i, 4), ...
        design_points_mm(i, 5), ...
        results_T(i), ...
        results_Z(i), ...
        feasibility_str{i});
end

% | t (mm) | L (mm) | n   | W (mm) | Y (mm) || T (deg C)       | Z (cost)     | Feasible?    |
% | 1      | 10     | 5   | 82     | 104    || 119.6108        | 3.0283       | No           |
% | 3      | 40     | 6   | 87     | 112    || 57.9734         | 10.6125      | Yes          |
% | 4      | 50     | 7   | 96     | 120    || 46.9450         | 16.7620      | No           |
% | 5      | 100    | 8   | 100    | 126    || 37.4745         | 39.7243      | No           |
