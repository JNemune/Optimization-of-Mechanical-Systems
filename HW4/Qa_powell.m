clear; clc; close all;

% Define optimization options
tol_x = 0;
tol_fun = 1e-5;
global fa_iter;
fa_iter = 0;

% [kp, ki, kd, N]
x0 = [10, 10, 1, 10];

tic;
[x_opt, fval, iter] = powell(@Fa, x0', tol_x, tol_fun);
elapsed_time = toc;

fprintf('Number of iterations: %d\n', fa_iter);
fprintf('Elapsed Time:         %.4f seconds\n', elapsed_time);
fprintf('Final objective function value (with penalty): %.6f\n', fval);
fprintf('\nOptimal Controller Parameters:\n');
fprintf('kp = %.4f\n', x_opt(1));
fprintf('ki = %.4f\n', x_opt(2));
fprintf('kd = %.4f\n', x_opt(3));
fprintf('N  = %.4f\n', x_opt(4));

kp_opt = x_opt(1);
ki_opt = x_opt(2);
kd_opt = x_opt(3);
N_opt = x_opt(4);

k = 0.25;
s = tf('s');
C_pid_opt = kp_opt + ki_opt / s + (kd_opt * s) / (s + N_opt);

tau_values = [1.0, 1.5, 2.0];

figure;
hold on;
grid on;
title('Step Response of Optimal PID Controller (powell, Qa) for Different \tau');
xlabel('Time (seconds)');
ylabel('Amplitude');

legend_entries = {};

for i = 1:length(tau_values)
    tau = tau_values(i);
    G_plant = k / (tau * s + 1);
    G_closed_loop = feedback(C_pid_opt * G_plant, 1);
    [y, t] = step(G_closed_loop);

    plot(t, y, 'LineWidth', 1.5);
    legend_entries{end + 1} = sprintf('\\tau = %.1f', tau);
end

tr_d = 0.15;
Mp_d = 0.125;
omega_n_d = 1.8 / tr_d;
zeta_d = -log(Mp_d) / sqrt(pi ^ 2 + log(Mp_d) ^ 2);
G_desired = (omega_n_d ^ 2) / (s ^ 2 + 2 * zeta_d * omega_n_d * s + omega_n_d ^ 2);
[y, t] = step(G_desired);
plot(t, y, 'k--', 'LineWidth', 2);
legend_entries{end + 1} = 'Desired Response';

legend(legend_entries, 'Location', 'southeast');
hold off;

% Display performance metrics for the nominal case (tau = 1.5)
tau_nominal = 1.5;
G_plant_nom = k / (tau_nominal * s + 1);
G_cl_nom = feedback(C_pid_opt * G_plant_nom, 1);
stats = stepinfo(G_cl_nom);
G_control_signal = feedback(C_pid_opt, G_plant_nom);
max_u = max(abs(step(G_control_signal)));

fprintf('\nPerformance Metrics at Nominal tau = 1.5:\n');
fprintf('Rise Time: %.4f s (Desired: %.2f s)\n', stats.RiseTime, tr_d);
fprintf('Overshoot: %.2f %% (Constraint: <= 25 %%)\n', stats.Overshoot);
fprintf('Peak Time: %.4f s\n', stats.PeakTime);
fprintf('Settling Time: %.4f s\n', stats.SettlingTime);
fprintf('Max Control Signal |u(t)|: %.2f (Constraint: <= 100)\n', max_u);

% Iter: 1
%         optimize in direction: [1.000000, 0.000000, 0.000000, 0.000000]
%                 alpha: 43.991292
%                 point: [53.991292, 10.000000, 1.000000, 10.000000]
%                 f(point): 0.035391
%                 delta_f: 0.149422
%                 idx_max: 1
%                 delta_f_max: 0.149422
%         optimize in direction: [0.000000, 1.000000, 0.000000, 0.000000]
%                 alpha: 69.676223
%                 point: [53.991292, 79.676223, 1.000000, 10.000000]
%                 f(point): 0.017780
%                 delta_f: 0.017610
%                 idx_max: 1
%                 delta_f_max: 0.149422
%         optimize in direction: [0.000000, 0.000000, 1.000000, 0.000000]
%                 alpha: 1.215707
%                 point: [53.991292, 79.676223, 2.215707, 10.000000]
%                 f(point): 0.017477
%                 delta_f: 0.000303
%                 idx_max: 1
%                 delta_f_max: 0.149422
%         optimize in direction: [0.000000, 0.000000, 0.000000, 1.000000]
%                 alpha: 30.162557
%                 point: [53.991292, 79.676223, 2.215707, 40.162557]
%                 f(point): 0.016990
%                 delta_f: 0.000487
%                 idx_max: 1
%                 delta_f_max: 0.149422
%         optimize in pattern direction: [43.991292, 69.676223, 1.215707, 30.162557]
%                 point: [97.982585, 149.352446, 3.431415, 70.325114]
%                 f(point): Inf
%                 f0: 0.184812
%         Pattern search: NO
%                 directions:
%                         [1.000000, 0.000000, 0.000000, 0.000000]
%                         [0.000000, 1.000000, 0.000000, 0.000000]
%                         [0.000000, 0.000000, 1.000000, 0.000000]
%                         [0.000000, 0.000000, 0.000000, 1.000000]
%         f0 - f: 0.167822
%         x0 - x: 87.756867
% Iter: 2
%         optimize in direction: [1.000000, 0.000000, 0.000000, 0.000000]
%                 alpha: -2.026844
%                 point: [51.964449, 79.676223, 2.215707, 40.162557]
%                 f(point): 0.016932
%                 delta_f: 0.000058
%                 idx_max: 1
%                 delta_f_max: 0.000058
%         optimize in direction: [0.000000, 1.000000, 0.000000, 0.000000]
%                 alpha: 0.000000
%                 point: [51.964449, 79.676223, 2.215707, 40.162557]
%                 f(point): 0.016932
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000058
%         optimize in direction: [0.000000, 0.000000, 1.000000, 0.000000]
%                 alpha: 1.159892
%                 point: [51.964449, 79.676223, 3.375599, 40.162557]
%                 f(point): 0.016875
%                 delta_f: 0.000056
%                 idx_max: 1
%                 delta_f_max: 0.000058
%         optimize in direction: [0.000000, 0.000000, 0.000000, 1.000000]
%                 alpha: 0.000000
%                 point: [51.964449, 79.676223, 3.375599, 40.162557]
%                 f(point): 0.016875
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000058
%         optimize in pattern direction: [-2.026844, 0.000000, 1.159892, 0.000000]
%                 point: [49.937605, 79.676223, 4.535491, 40.162557]
%                 f(point): 0.016954
%                 f0: 0.016990
%         pattern search? YES
%                 alpha: 0.000000
%                 point: [51.964449, 79.676223, 3.375599, 40.162557]
%                 f(point): 0.016875
%                 directions:
%                         [-2.026844, 0.000000, 1.159892, 0.000000]
%                         [0.000000, 1.000000, 0.000000, 0.000000]
%                         [0.000000, 0.000000, 1.000000, 0.000000]
%                         [0.000000, 0.000000, 0.000000, 1.000000]
%         f0 - f: 0.000115
%         x0 - x: 2.335261
% Iter: 3
%         optimize in direction: [-2.026844, 0.000000, 1.159892, 0.000000]
%                 alpha: 0.000000
%                 point: [51.964449, 79.676223, 3.375599, 40.162557]
%                 f(point): 0.016875
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000000
%         optimize in direction: [0.000000, 1.000000, 0.000000, 0.000000]
%                 alpha: 0.000000
%                 point: [51.964449, 79.676223, 3.375599, 40.162557]
%                 f(point): 0.016875
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000000
%         optimize in direction: [0.000000, 0.000000, 1.000000, 0.000000]
%                 alpha: 0.000000
%                 point: [51.964449, 79.676223, 3.375599, 40.162557]
%                 f(point): 0.016875
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000000
%         optimize in direction: [0.000000, 0.000000, 0.000000, 1.000000]
%                 alpha: 0.000000
%                 point: [51.964449, 79.676223, 3.375599, 40.162557]
%                 f(point): 0.016875
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000000
%         optimize in pattern direction: [0.000000, 0.000000, 0.000000, 0.000000]
%                 point: [51.964449, 79.676223, 3.375599, 40.162557]
%                 f(point): 0.016875
%                 f0: 0.016875
%         Pattern search: NO
%                 directions:
%                         [-2.026844, 0.000000, 1.159892, 0.000000]
%                         [0.000000, 1.000000, 0.000000, 0.000000]
%                         [0.000000, 0.000000, 1.000000, 0.000000]
%                         [0.000000, 0.000000, 0.000000, 1.000000]
%         f0 - f: 0.000000
%         x0 - x: 0.000000
% Number of iterations: 215
% Elapsed Time:         51.6910 seconds
% Final objective function value (with penalty): 0.016875

% Optimal Controller Parameters:
% kp = 51.9644
% ki = 79.6762
% kd = 3.3756
% N  = 40.1626

% Performance Metrics at Nominal tau = 1.5:
% Rise Time: 0.2084 s (Desired: 0.15 s)
% Overshoot: 5.26 % (Constraint: <= 25 %)
% Peak Time: 0.5720 s
% Settling Time: 1.2765 s
% Max Control Signal |u(t)|: 55.34 (Constraint: <= 100)