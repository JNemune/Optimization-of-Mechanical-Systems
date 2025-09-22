clear; clc; close all;

x1 = linspace(-15, 25, 1000);
% g1: 2 * x1 - x2 - 4 >= 0;
% g2: 2 * x1 - 7 * x2 + 10 <= 0;
% g3: x2 ^ 2 + (x1 - 2) ^ 2 - 10 ^ 2 <= 0;
y1 = 2 .* x1 - 4; % <=
y2 = (2 .* x1 + 10) / 7; % >=
y3 = sqrt(10 ^ 2 - (x1 - 2) .^ 2); % <=
y4 = -sqrt(10 ^ 2 - (x1 - 2) .^ 2); % >=

plot(x1, y1, "Color", "red");
hold on;
plot(x1, y2, "Color", "green");
plot(x1, y3, "Color", "blue");
plot(x1, y4, "Color", "blue");
xlim([-15, 25])
ylim([-15, 25])
axis square;
legend("$2x_1 - x_2 - 4 \geq 0$", "$2x_1 - 7x_2 + 10 \leq 0$", "$x_2^2 + (x_1 - 2)^2 - 10^2 \leq 0$", "Interpreter", "latex")
grid on;
hold off;
