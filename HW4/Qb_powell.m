clear; clc; close all;

% Define optimization options
tol_x = 0;
tol_fun = 1e-5;
global fb_iter;
fb_iter = 0;

% [kp, ki, kd, N]
x0 = [10, 10, 1, 10];

tic;
[x_opt, fval, iter] = powell(@Fb, x0', tol_x, tol_fun);
elapsed_time = toc;

fprintf('Number of iterations: %d\n', fb_iter);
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
title('Step Response of Optimal PID Controller (powell, Qb) for Different \tau');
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
%                 alpha: 72.114578
%                 point: [82.114578, 10.000000, 1.000000, 10.000000]
%                 f(point): 0.024731
%                 delta_f: 0.718355
%                 idx_max: 1
%                 delta_f_max: 0.718355
%         optimize in direction: [0.000000, 1.000000, 0.000000, 0.000000]
%                 alpha: 89.782940
%                 point: [82.114578, 99.782940, 1.000000, 10.000000]
%                 f(point): 0.008069
%                 delta_f: 0.016662
%                 idx_max: 1
%                 delta_f_max: 0.718355
%         optimize in direction: [0.000000, 0.000000, 1.000000, 0.000000]
%                 alpha: 6.417742
%                 point: [82.114578, 99.782940, 7.417742, 10.000000]
%                 f(point): 0.007217
%                 delta_f: 0.000852
%                 idx_max: 1
%                 delta_f_max: 0.718355
%         optimize in direction: [0.000000, 0.000000, 0.000000, 1.000000]
%                 alpha: 14.052002
%                 point: [82.114578, 99.782940, 7.417742, 24.052002]
%                 f(point): 0.007051
%                 delta_f: 0.000166
%                 idx_max: 1
%                 delta_f_max: 0.718355
%         optimize in pattern direction: [72.114578, 89.782940, 6.417742, 14.052002]
%                 point: [154.229156, 189.565879, 13.835485, 38.104005]
%                 f(point): Inf
%                 f0: 0.743086
%         Pattern search: NO
%                 directions:
%                         [1.000000, 0.000000, 0.000000, 0.000000]
%                         [0.000000, 1.000000, 0.000000, 0.000000]
%                         [0.000000, 0.000000, 1.000000, 0.000000]
%                         [0.000000, 0.000000, 0.000000, 1.000000]
%         f0 - f: 0.736035
%         x0 - x: 116.190081
% Iter: 2
%         optimize in direction: [1.000000, 0.000000, 0.000000, 0.000000]
%                 alpha: -0.810186
%                 point: [81.304392, 99.782940, 7.417742, 24.052002]
%                 f(point): 0.007043
%                 delta_f: 0.000008
%                 idx_max: 1
%                 delta_f_max: 0.000008
%         optimize in direction: [0.000000, 1.000000, 0.000000, 0.000000]
%                 alpha: 0.000000
%                 point: [81.304392, 99.782940, 7.417742, 24.052002]
%                 f(point): 0.007043
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000008
%         optimize in direction: [0.000000, 0.000000, 1.000000, 0.000000]
%                 alpha: 0.687404
%                 point: [81.304392, 99.782940, 8.105147, 24.052002]
%                 f(point): 0.007037
%                 delta_f: 0.000006
%                 idx_max: 1
%                 delta_f_max: 0.000008
%         optimize in direction: [0.000000, 0.000000, 0.000000, 1.000000]
%                 alpha: 0.000000
%                 point: [81.304392, 99.782940, 8.105147, 24.052002]
%                 f(point): 0.007037
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000008
%         optimize in pattern direction: [-0.810186, 0.000000, 0.687404, 0.000000]
%                 point: [80.494206, 99.782940, 8.792551, 24.052002]
%                 f(point): 0.007029
%                 f0: 0.007051
%         pattern search? YES
%                 alpha: 0.680783
%                 point: [80.752831, 99.782940, 8.573119, 24.052002]
%                 f(point): 0.007031
%                 directions:
%                         [-0.810186, 0.000000, 0.687404, 0.000000]
%                         [0.000000, 1.000000, 0.000000, 0.000000]
%                         [0.000000, 0.000000, 1.000000, 0.000000]
%                         [0.000000, 0.000000, 0.000000, 1.000000]
%         f0 - f: 0.000019
%         x0 - x: 1.785847
% Iter: 3
%         optimize in direction: [-0.810186, 0.000000, 0.687404, 0.000000]
%                 alpha: 0.000000
%                 point: [80.752831, 99.782940, 8.573119, 24.052002]
%                 f(point): 0.007031
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000000
%         optimize in direction: [0.000000, 1.000000, 0.000000, 0.000000]
%                 alpha: 0.000000
%                 point: [80.752831, 99.782940, 8.573119, 24.052002]
%                 f(point): 0.007031
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000000
%         optimize in direction: [0.000000, 0.000000, 1.000000, 0.000000]
%                 alpha: 0.000000
%                 point: [80.752831, 99.782940, 8.573119, 24.052002]
%                 f(point): 0.007031
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000000
%         optimize in direction: [0.000000, 0.000000, 0.000000, 1.000000]
%                 alpha: 0.000000
%                 point: [80.752831, 99.782940, 8.573119, 24.052002]
%                 f(point): 0.007031
%                 delta_f: 0.000000
%                 idx_max: 1
%                 delta_f_max: 0.000000
%         optimize in pattern direction: [0.000000, 0.000000, 0.000000, 0.000000]
%                 point: [80.752831, 99.782940, 8.573119, 24.052002]
%                 f(point): 0.007031
%                 f0: 0.007031
%         Pattern search: NO
%                 directions:
%                         [-0.810186, 0.000000, 0.687404, 0.000000]
%                         [0.000000, 1.000000, 0.000000, 0.000000]
%                         [0.000000, 0.000000, 1.000000, 0.000000]
%                         [0.000000, 0.000000, 0.000000, 1.000000]
%         f0 - f: 0.000000
%         x0 - x: 0.000000
% Number of iterations: 233
% Elapsed Time:         75.4495 seconds
% Final objective function value (with penalty): 0.007031

% Optimal Controller Parameters:
% kp = 80.7528
% ki = 99.7829
% kd = 8.5731
% N  = 24.0520

% Performance Metrics at Nominal tau = 1.5:
% Rise Time: 0.1512 s (Desired: 0.15 s)
% Overshoot: 2.64 % (Constraint: <= 25 %)
% Peak Time: 0.4858 s
% Settling Time: 0.7887 s
% Max Control Signal |u(t)|: 89.33 (Constraint: <= 100)