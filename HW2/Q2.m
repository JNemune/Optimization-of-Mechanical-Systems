clear; clc; close all;

syms x1 x2;
f_sym = -exp(- ((x1 - 2) ^ 2 + (x2 - 3) ^ 2)) - exp(- ((x1 - 8) ^ 2 + (x2 - 6) ^ 2)) + 0.422 * x1 + 0.745 * x2 - 0.0259 * x1 * x2;
g1_sym = -2 * x1 + x2 + 4; % Standard form: g <= 0
g2_sym = 2 * x1 - 7 * x2 + 10; % Standard form: g <= 0
g3_sym = (x1 - 2) ^ 2 + x2 ^ 2 - 100; % Standard form: g <= 0

% Convert to MATLAB functions for plotting and numerical solving
f = matlabFunction(f_sym);
g1 = matlabFunction(g1_sym);
g2 = matlabFunction(g2_sym);
g3 = matlabFunction(g3_sym);

figure;
hold on;
% Plot objective function contours
fcontour(f, [-10 20 -5 15], 'LevelStep', 0.5, 'LineWidth', 1);
colorbar;
title('Objective Function and Feasible Region');
xlabel('x1');
ylabel('x2');

% Plot constraint boundaries (where g(x) = 0)
g1_plot = fimplicit(g1_sym, [-10 20 -5 15], 'r', 'LineWidth', 2);
g2_plot = fimplicit(g2_sym, [-10 20 -5 15], 'm', 'LineWidth', 2);
g3_plot = fimplicit(g3_sym, [-10 20 -5 15], 'b', 'LineWidth', 2);
legend('f(x1,x2) Contours', 'g1=0', 'g2=0', 'g3=0');
axis equal;
grid on;

% Add the solution from Case 7 to the plot
plot(3.167, 2.333, 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
text(3.167 + 0.5, 2.333, 'KKT Point (Case 7)', 'Color', 'g', 'FontSize', 12);
hold off;

% hessian f
Hf = hessian(f_sym);
vpa(eig(subs(HF, [x1, x2], [6.64157, 5.8488])), 4);
% -0.8513   x   not convex
%   0.315
